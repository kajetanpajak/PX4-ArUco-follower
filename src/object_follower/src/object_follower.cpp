// PX4 external flight mode: search for an ArUco marker, then fly over it and
// keep following it.
//
// Input: /aruco_detections (aruco_opencv_msgs/ArucoDetection) from
// aruco_opencv, marker poses in the camera optical frame. Only the marker with
// the configured marker_id is followed. Assumes the downward camera of the
// x500_mono_cam_down model.
//
// The marker's horizontal position and velocity are tracked with an
// alpha-beta filter (constant-velocity model). When the marker is lost the
// drone flies to where the filter predicts it is, for up to predict_horizon
// seconds, and only then waits and falls back to searching.
//
// Two ways of flying to the marker:
//  - far from it (more than 2 * track_radius): goto setpoint. Smooth, speed
//    and acceleration limited, but it plans to stop at the target, so it
//    trails behind a target that keeps moving;
//  - close to it (within track_radius, at approach altitude): trajectory
//    setpoint with horizontal velocity = marker velocity (feedforward) +
//    track_gain * position error, so the drone keeps pace with the marker
//    instead of lagging behind it.
//
// No backtracking (no_backtrack): the drone never flies against the
// marker's direction of travel. If it is ahead of the marker (overshot it, or
// the prediction ran ahead while the marker was hidden under something), it
// only corrects sideways and waits for the marker to come to it. Flying back
// and then having to turn around again is what loses a marker coming out
// from under an obstacle.
//
// Search: an expanding square spiral at search altitude around the last
// estimated marker position, first leg along the marker's last direction of
// travel. Restarts from the centre once it exceeds search_max_radius.
//
// Landing needs clearance: the land parameter, off by default, so the drone
// only follows. `ros2 param set /object_follower land true` clears it to
// land; set back to false it aborts a descent. Clearance is used up by a
// touchdown (land is reset to false), so the next flight only follows again.
// Once cleared and the drone has tracked the marker within
// land_start_radius for land_settle_time, it descends onto the marker's
// platform while still tracking it (velocity feedforward + land_track_gain *
// position error, no no_backtrack: it must be able to correct backwards).
// Height above the platform comes from the marker's pose (its z), not from
// the drone's altitude, so the platform's height does not matter. Descent at
// descent_speed, below land_slow_height at land_speed.
//  - Abort: above land_blind_height, losing the marker for land_lost_timeout
//    or drifting more than land_abort_radius from it stops the descent: the
//    drone brakes and climbs straight up to approach altitude, then follows
//    again (and retries once settled). Losing the marker while low means
//    something is between the drone and the marker, so up is the safe way.
//  - Below land_blind_height the marker may no longer fit in the image: the
//    last part is flown on the filter's prediction.
//  - Touchdown: low above the platform and no longer descending although
//    commanded to. PX4's own land detector would not see a landing on a
//    platform moving faster than LNDMC_XY_VEL_MAX, so with land_disarm the
//    mode disarms (forced) itself and the drone rides on the platform.

#include <Eigen/Core>
#include <algorithm>
#include <aruco_opencv_msgs/msg/aruco_detection.hpp>
#include <cmath>
#include <optional>
#include <geometry_msgs/msg/pose.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/node_with_mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/utils/geometry.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

static const std::string kModeName = "Object Follow";

class ObjectFollowMode : public px4_ros2::ModeBase {
public:
  explicit ObjectFollowMode(rclcpp::Node &node)
      : ModeBase(node, Settings{kModeName}.preventArming(true)), _node(node) {
    _goto_setpoint =
        std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this);
    _trajectory_setpoint =
        std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
    _local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
    _attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);
    // Same topic as px4_ros2's own commands (e.g. its VTOL transitions).
    _vehicle_command_pub = node.create_publisher<px4_msgs::msg::VehicleCommand>(
        topicNamespacePrefix() + "fmu/in/vehicle_command" +
            px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleCommand>(),
        1);

    node.declare_parameter("search_altitude", 10.0);
    node.declare_parameter("approach_altitude", 2.5);
    node.declare_parameter("search_spacing", 12.0);
    node.declare_parameter("search_max_radius", 30.0);
    node.declare_parameter("lost_timeout", 3.0);
    node.declare_parameter("reacquire_wait", 3.0);
    node.declare_parameter("marker_id", 0);
    node.declare_parameter("predict_horizon", 4.0);
    node.declare_parameter("filter_alpha", 0.3);
    node.declare_parameter("filter_beta", 0.05);
    node.declare_parameter("max_target_speed", 5.0);
    node.declare_parameter("outlier_distance", 3.0);
    node.declare_parameter("track_radius", 2.0);
    node.declare_parameter("track_gain", 1.0);
    node.declare_parameter("no_backtrack", true);
    node.declare_parameter("land", false);
    node.declare_parameter("land_start_radius", 0.5);
    node.declare_parameter("land_settle_time", 2.0);
    node.declare_parameter("descent_speed", 1.5);
    node.declare_parameter("land_speed", 0.5);
    node.declare_parameter("land_slow_height", 2.0);
    node.declare_parameter("land_track_gain", 1.5);
    node.declare_parameter("land_abort_radius", 1.0);
    node.declare_parameter("land_lost_timeout", 0.3);
    node.declare_parameter("land_blind_height", 0.5);
    node.declare_parameter("land_disarm", true);
    loadParameters();


    // All parameters can be changed at runtime (ros2 param set): bad values
    // are rejected, accepted ones take effect on the next setpoint update.
    _validate_params_handle = node.add_on_set_parameters_callback(
        [](const std::vector<rclcpp::Parameter> &params) {
          return validateParameters(params);
        });
    _apply_params_handle = node.add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params) {
          const int64_t old_marker_id = _marker_id;
          const bool old_land = _land;
          loadParameters();
          for (const auto &p : params) {
            RCLCPP_INFO(_node.get_logger(), "Parameter %s = %s",
                        p.get_name().c_str(), p.value_to_string().c_str());
          }
          if (_marker_id != old_marker_id) {
            onMarkerIdChanged();
          }
          if (_land != old_land) {
            RCLCPP_INFO(_node.get_logger(),
                        _land ? "Landing cleared: landing once settled over "
                                "the marker"
                              : "Landing clearance withdrawn: following only");
          }
        });

    _detection_sub =
        node.create_subscription<aruco_opencv_msgs::msg::ArucoDetection>(
            "/aruco_detections", rclcpp::QoS(10),
            [this](aruco_opencv_msgs::msg::ArucoDetection::UniquePtr msg) {
              onDetection(*msg);
            });
  }

  void onActivate() override {
    startSearch(_local_position->positionNed().head<2>(),
                _local_position->heading());
    RCLCPP_INFO(_node.get_logger(), "Activated, searching");
  }

  void onDeactivate() override {}

  void updateSetpoint(float /*dt_s*/) override {
    const bool marker_fresh =
        _has_marker &&
        (_node.now() - _last_marker_time).seconds() < _lost_timeout_s;

    switch (_state) {
    case State::Search: {
      // Fly the spiral corner by corner. Heading stays along the spiral's
      // axes, so the camera footprint (wider than long) stays aligned with
      // the legs.
      const Eigen::Vector2f corner = searchCorner(_search_corner);
      _goto_setpoint->update({corner.x(), corner.y(), -_search_altitude_m},
                             _search_heading_rad);

      const Eigen::Vector2f position = _local_position->positionNed().head<2>();
      if ((position - corner).norm() < kSearchCornerRadiusM) {
        ++_search_corner;
        const Eigen::Vector2f next = searchOffset(_search_corner);
        if (next.cwiseAbs().maxCoeff() > _search_max_radius_m) {
          RCLCPP_INFO(_node.get_logger(),
                      "Search spiral reached %.0f m, starting it over",
                      _search_max_radius_m);
          _search_corner = 0;
        }
      }

      if (marker_fresh) {
        RCLCPP_INFO(_node.get_logger(), "Marker found, approaching");
        _state = State::Approach;
      }
    } break;

    case State::Approach: {
      // Fly over the estimated marker position. Re-targeting on every
      // update is what makes this follow a moving marker; the prediction
      // also makes up for the time since the last detection.
      flyOverMarker();

      if (!marker_fresh) {
        RCLCPP_WARN(_node.get_logger(),
                    "Marker lost, flying to its predicted position "
                    "(velocity %.2f, %.2f m/s)",
                    _marker_vel_ne.x(), _marker_vel_ne.y());
        _arrived = false;
        _settled_since.reset();
        _state = State::Reacquire;
      } else if (_land && !settledOverMarker()) {
        RCLCPP_INFO_THROTTLE(
            _node.get_logger(), *_node.get_clock(), 3000,
            "Cleared to land, waiting to be over the marker: %.1f m from it "
            "(need < %.1f m for %.1f s)%s",
            (predictedMarker() - _local_position->positionNed().head<2>()).norm(),
            _land_start_radius_m, _land_settle_time_s,
            _tracking ? "" : ", not tracking yet");
      } else if (_land) {
        RCLCPP_INFO(_node.get_logger(), "Settled over the marker, descending "
                    "(%.1f m above it)", heightAboveMarker());
        _contact_since.reset();
        _state = State::Descend;
      }
    } break;

    case State::Reacquire: {
      // Same setpoint as Approach: no new detections, so the target moves
      // along the predicted track, then stops after predict_horizon. Wait
      // there a little before giving up. Arrival is measured to where the
      // drone was actually sent: with no_backtrack, a drone that is ahead of
      // the prediction waits where it is and never reaches the prediction.
      const Eigen::Vector2f goal = flyOverMarker();

      if (marker_fresh) {
        RCLCPP_INFO(_node.get_logger(), "Marker found again, following");
        _state = State::Approach;
        break;
      }

      // Only count arrival once the prediction has stopped moving, otherwise
      // the wait could start (and run out) while still chasing the track.
      const bool prediction_done =
          (_node.now() - _last_marker_time).seconds() >= _predict_horizon_s;
      const Eigen::Vector2f position = _local_position->positionNed().head<2>();
      if (!_arrived && prediction_done &&
          (position - goal).norm() < kArrivedRadiusM) {
        _arrived = true;
        _arrived_time = _node.now();
      }
      if (_arrived &&
          (_node.now() - _arrived_time).seconds() > _reacquire_wait_s) {
        RCLCPP_WARN(_node.get_logger(),
                    "Marker not at its predicted position, searching");
        // Spiral around the prediction, first leg the way the marker went.
        const auto direction = markerDirection();
        startSearch(predictedMarker(),
                    direction ? std::atan2(direction->y(), direction->x())
                              : _local_position->heading());
      }
    } break;

    case State::Descend: {
      const Eigen::Vector3f position = _local_position->positionNed();
      const Eigen::Vector2f marker = predictedMarker();
      const float error = (marker - position.head<2>()).norm();
      const float height = heightAboveMarker();
      const double since_seen_s = (_node.now() - _last_marker_time).seconds();

      if (!_land) {
        abortLanding("landing switched off");
        break;
      }
      if (height > _land_blind_height_m) {
        if (since_seen_s > _land_lost_timeout_s) {
          abortLanding("marker lost");
          break;
        }
        if (error > _land_abort_radius_m) {
          abortLanding("too far from the marker");
          break;
        }
      }

      // Touchdown: commanded down, but not going down any more.
      if (height < kTouchdownHeightM &&
          std::abs(_local_position->velocityNed().z()) < kTouchdownSpeedMS) {
        if (!_contact_since) {
          _contact_since = _node.now();
        } else if ((_node.now() - *_contact_since).seconds() > kTouchdownTimeS) {
          touchdown(marker - position.head<2>());
          break;
        }
      } else {
        _contact_since.reset();
      }

      // Same tracking law as in flyOverMarker, but without no_backtrack and
      // with its own gain: the drone has to end up on the marker.
      const Eigen::Vector2f velocity =
          predictedVelocity() + _land_track_gain * (marker - position.head<2>());
      const float descent = height > _land_slow_height_m ? _descent_speed_m_s
                                                         : _land_speed_m_s;
      _trajectory_setpoint->update(px4_ros2::TrajectorySetpoint{}
                                       .withHorizontalVelocity(velocity)
                                       .withVelocityZ(descent)
                                       .withYaw(_tracking_heading_rad));
    } break;

    case State::Abort: {
      // Brake and climb straight up (goto smoother), then follow again.
      _goto_setpoint->update(
          {_abort_position_ne.x(), _abort_position_ne.y(), -_approach_altitude_m},
          _tracking_heading_rad);
      if (std::abs(_local_position->positionNed().z() + _approach_altitude_m) <
          kTrackMaxVerticalErrorM) {
        if (marker_fresh) {
          RCLCPP_INFO(_node.get_logger(), "Back at approach altitude, following");
          _state = State::Approach;
        } else {
          RCLCPP_INFO(_node.get_logger(),
                      "Back at approach altitude, marker not in view");
          _arrived = false;
          _state = State::Reacquire;
        }
      }
    } break;

    case State::Landed: {
      // Until the disarm takes effect (or for good, without land_disarm):
      // move with the platform and keep pressing down onto it.
      _trajectory_setpoint->update(px4_ros2::TrajectorySetpoint{}
                                       .withHorizontalVelocity(predictedVelocity())
                                       .withVelocityZ(_land_speed_m_s)
                                       .withYaw(_tracking_heading_rad));
    } break;
    }
  }

private:
  void startSearch(const Eigen::Vector2f &center_ne, float heading_rad) {
    _search_center_ne = center_ne;
    _search_heading_rad = heading_rad;
    _search_corner = 0;
    _tracking = false;
    _state = State::Search;
  }

  // True once the drone has been tracking the marker, within
  // land_start_radius of it, for land_settle_time.
  bool settledOverMarker() {
    const float error =
        (predictedMarker() - _local_position->positionNed().head<2>()).norm();
    if (!_tracking || error > _land_start_radius_m) {
      _settled_since.reset();
      return false;
    }
    if (!_settled_since) {
      _settled_since = _node.now();
    }
    return (_node.now() - *_settled_since).seconds() >= _land_settle_time_s;
  }

  // Height of the drone (body origin) above the marker, from the marker's
  // last estimated depth: what the descent is about, whatever the platform's
  // own height.
  float heightAboveMarker() const {
    return _marker_down_ned - _local_position->positionNed().z();
  }

  void abortLanding(const char *reason) {
    RCLCPP_WARN(_node.get_logger(),
                "Landing aborted (%s) %.1f m above the marker, climbing back",
                reason, heightAboveMarker());
    _abort_position_ne = _local_position->positionNed().head<2>();
    _tracking = false;  // re-enter tracking from goto once back up
    _settled_since.reset();
    _state = State::Abort;
  }

  void touchdown(const Eigen::Vector2f &offset_ne) {
    const float offset = offset_ne.norm();
    if (offset > kPlatformHalfSizeM) {
      RCLCPP_WARN(_node.get_logger(),
                  "Touchdown %.2f m from the marker: probably beside the "
                  "platform", offset);
    } else {
      RCLCPP_INFO(_node.get_logger(), "Touchdown, %.2f m from the marker",
                  offset);
    }
    if (_land_disarm) {
      // Forced (param2 = 21196): PX4 refuses a normal disarm while its land
      // detector thinks the drone is flying, which it does on a platform
      // moving faster than LNDMC_XY_VEL_MAX.
      px4_msgs::msg::VehicleCommand cmd{};
      cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
      cmd.param1 = 0.f;
      cmd.param2 = 21196.f;
      cmd.target_system = 0;
      cmd.target_component = 1;
      cmd.from_external = true;
      _vehicle_command_pub->publish(cmd);
      RCLCPP_INFO(_node.get_logger(), "Disarming");
    }
    _state = State::Landed;
    // Clearance used up: the next flight follows until cleared again.
    _node.set_parameter(rclcpp::Parameter("land", false));
  }

  // Corner `index` of the expanding square spiral, relative to its centre,
  // in its own axes (x: first leg, along the search heading; y: to the
  // right). Legs are 1, 1, 2, 2, 3, 3, ... times search_spacing long, so
  // neighbouring parallel legs are search_spacing apart.
  Eigen::Vector2f searchOffset(int index) const {
    static const Eigen::Vector2f kDirections[4] = {
        {1.f, 0.f}, {0.f, 1.f}, {-1.f, 0.f}, {0.f, -1.f}};
    Eigen::Vector2f offset = Eigen::Vector2f::Zero();
    for (int leg = 0; leg < index; ++leg) {
      offset += kDirections[leg % 4] * (leg / 2 + 1) * _search_spacing_m;
    }
    return offset;
  }

  // The same corner in NED (north, east).
  Eigen::Vector2f searchCorner(int index) const {
    const Eigen::Vector2f offset = searchOffset(index);
    const float c = std::cos(_search_heading_rad);
    const float s = std::sin(_search_heading_rad);
    // Search axes -> NED: x along the heading, y 90 deg clockwise of it.
    return _search_center_ne + Eigen::Vector2f{c * offset.x() - s * offset.y(),
                                               s * offset.x() + c * offset.y()};
  }

  // Unit vector of the marker's direction of travel, if no_backtrack is on
  // and the marker moves fast enough for the direction to mean something.
  std::optional<Eigen::Vector2f> markerDirection() const {
    const float speed = _marker_vel_ne.norm();
    if (!_no_backtrack || !_has_marker || speed < kMinDirectionSpeedMS) {
      return std::nullopt;
    }
    return Eigen::Vector2f{_marker_vel_ne / speed};
  }

  // Sends the setpoint that puts the drone over the predicted marker
  // position, at approach altitude. Returns where the drone was sent: the
  // marker, or with no_backtrack and the drone ahead of the marker, the
  // point level with the drone along the marker's track (wait there).
  Eigen::Vector2f flyOverMarker() {
    const Eigen::Vector2f marker = predictedMarker();
    const Eigen::Vector3f target{marker.x(), marker.y(), -_approach_altitude_m};
    const Eigen::Vector3f position = _local_position->positionNed();
    const float horizontal_error = (target - position).head<2>().norm();
    const float vertical_error = std::abs(target.z() - position.z());

    // Along-track distance from the drone to the marker: negative = the
    // drone is ahead of it. Going there would mean flying against the
    // marker's motion; drop that part and keep only the sideways one.
    const auto direction = markerDirection();
    Eigen::Vector2f goal = marker;
    if (direction) {
      const float along = (marker - position.head<2>()).dot(*direction);
      if (along < 0.f) {
        goal -= along * *direction;
      }
    }

    // Hysteresis between the two, so they don't flicker at the boundary:
    // every switch back to goto restarts PX4's goto smoother from zero
    // velocity, which brakes the drone.
    if (!_tracking && horizontal_error < _track_radius_m &&
        vertical_error < kTrackMaxVerticalErrorM) {
      _tracking = true;
      _tracking_heading_rad = _local_position->heading();
      RCLCPP_INFO(_node.get_logger(), "Close to the marker, tracking");
    } else if (_tracking && horizontal_error > 2.f * _track_radius_m) {
      _tracking = false;
      RCLCPP_WARN(_node.get_logger(),
                  "%.1f m from the marker, back to goto",
                  horizontal_error);
    }

    if (_tracking) {
      // Horizontal velocity = marker velocity (feedforward) + P * position
      // error. Computed here rather than left to PX4 (position +
      // velocity setpoint) so the backwards part can be removed: ahead of
      // the marker the drone slows down to a stop along the track, never
      // reverses. Continuous: at the marker, full marker speed; ahead by
      // speed / track_gain or more, zero along the track. PX4 still limits
      // the speed (MPC_XY_VEL_MAX) and holds altitude.
      // Heading is held where tracking started: with the camera looking
      // down, it doesn't matter for keeping the marker in view.
      Eigen::Vector2f velocity =
          predictedVelocity() + _track_gain * (marker - position.head<2>());
      if (direction) {
        const float along = velocity.dot(*direction);
        if (along < 0.f) {
          velocity -= along * *direction;
        }
      }
      _trajectory_setpoint->update(px4_ros2::TrajectorySetpoint{}
                                       .withHorizontalVelocity(velocity)
                                       .withPositionZ(target.z())
                                       .withYaw(_tracking_heading_rad));
    } else {
      _goto_setpoint->update({goal.x(), goal.y(), target.z()});
    }
    return goal;
  }

  void onMarkerIdChanged() {
    // The old marker's track says nothing about the new one: forget it, and
    // look for the new marker from here.
    _has_marker = false;
    _outlier_count = 0;
    if (_state != State::Search) {
      startSearch(_local_position->positionNed().head<2>(),
                  _local_position->heading());
    }
    RCLCPP_INFO(_node.get_logger(), "Following marker %ld now, searching",
                static_cast<long>(_marker_id));
  }

  void loadParameters() {
    _search_altitude_m = _node.get_parameter("search_altitude").as_double();
    _approach_altitude_m =
        _node.get_parameter("approach_altitude").as_double();
    _search_spacing_m = _node.get_parameter("search_spacing").as_double();
    _search_max_radius_m =
        _node.get_parameter("search_max_radius").as_double();
    _lost_timeout_s = _node.get_parameter("lost_timeout").as_double();
    _reacquire_wait_s = _node.get_parameter("reacquire_wait").as_double();
    _marker_id = _node.get_parameter("marker_id").as_int();
    _predict_horizon_s = _node.get_parameter("predict_horizon").as_double();
    _filter_alpha = _node.get_parameter("filter_alpha").as_double();
    _filter_beta = _node.get_parameter("filter_beta").as_double();
    _max_target_speed_m_s = _node.get_parameter("max_target_speed").as_double();
    _outlier_distance_m = _node.get_parameter("outlier_distance").as_double();
    _track_radius_m = _node.get_parameter("track_radius").as_double();
    _track_gain = _node.get_parameter("track_gain").as_double();
    _no_backtrack = _node.get_parameter("no_backtrack").as_bool();
    _land = _node.get_parameter("land").as_bool();
    _land_start_radius_m = _node.get_parameter("land_start_radius").as_double();
    _land_settle_time_s = _node.get_parameter("land_settle_time").as_double();
    _descent_speed_m_s = _node.get_parameter("descent_speed").as_double();
    _land_speed_m_s = _node.get_parameter("land_speed").as_double();
    _land_slow_height_m = _node.get_parameter("land_slow_height").as_double();
    _land_track_gain = _node.get_parameter("land_track_gain").as_double();
    _land_abort_radius_m = _node.get_parameter("land_abort_radius").as_double();
    _land_lost_timeout_s = _node.get_parameter("land_lost_timeout").as_double();
    _land_blind_height_m = _node.get_parameter("land_blind_height").as_double();
    _land_disarm = _node.get_parameter("land_disarm").as_bool();
  }

  static rcl_interfaces::msg::SetParametersResult
  validateParameters(const std::vector<rclcpp::Parameter> &params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &p : params) {
      // Wrong types are rejected by ROS itself (declared types are fixed).
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        continue;
      }
      const std::string &name = p.get_name();
      const double v = p.as_double();
      if ((name == "search_altitude" || name == "approach_altitude" ||
           name == "max_target_speed" || name == "outlier_distance" ||
           name == "track_radius" || name == "track_gain" ||
           name == "search_spacing" || name == "search_max_radius" ||
           name == "land_start_radius" || name == "descent_speed" ||
           name == "land_speed" || name == "land_track_gain" ||
           name == "land_abort_radius") &&
          v <= 0.0) {
        result.reason = name + " must be > 0";
      } else if ((name == "lost_timeout" || name == "reacquire_wait" ||
                  name == "predict_horizon" || name == "land_settle_time" ||
                  name == "land_slow_height" || name == "land_lost_timeout" ||
                  name == "land_blind_height") &&
                 v < 0.0) {
        result.reason = name + " must be >= 0";
      } else if (name == "filter_alpha" && (v <= 0.0 || v > 1.0)) {
        result.reason = "filter_alpha must be in (0, 1]";
      } else if (name == "filter_beta" && (v < 0.0 || v >= 2.0)) {
        result.reason = "filter_beta must be in [0, 2)";
      }
      if (!result.reason.empty()) {
        result.successful = false;
        break;
      }
    }
    return result;
  }

  void onDetection(const aruco_opencv_msgs::msg::ArucoDetection &msg) {
    const rclcpp::Time stamp(msg.header.stamp);
    for (const auto &marker : msg.markers) {
      if (marker.marker_id == _marker_id) {
        onMarker(marker.pose, stamp);
        return;
      }
    }
  }

  void onMarker(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp) {
    // Camera optical frame -> body FRD for the downward camera (pitched +90
    // deg):
    //   optical x (image right) = body right   -> FRD  y
    //   optical y (image down)  = body back    -> FRD -x
    //   optical z (lens axis)   = body down    -> FRD  z
    // TODO: verify the signs in sim (hover over the marker, nudge, watch
    // /aruco_detections).
    const Eigen::Vector3f offset_frd{static_cast<float>(-pose.position.y),
                                     static_cast<float>(pose.position.x),
                                     static_cast<float>(pose.position.z)};

    // Full attitude (body FRD -> NED), not just heading: when the drone tilts
    // to chase the marker, the camera looks sideways by that much.
    const Eigen::Vector3f offset_ned = _attitude->attitude() * offset_frd;

    const Eigen::Vector3f marker_ned =
        _local_position->positionNed() + offset_ned;
    updateFilter(marker_ned, stamp);
  }

  // Alpha-beta filter: predict with constant velocity, then pull position
  // and velocity towards the measurement. Bigger alpha/beta = trusts
  // detections more (faster reaction, noisier velocity).
  // The marker's depth (NED z) is only smoothed: it barely changes.
  void updateFilter(const Eigen::Vector3f &measured_ned,
                    const rclcpp::Time &stamp) {
    const Eigen::Vector2f measured_ne = measured_ned.head<2>();
    const float measured_down = measured_ned.z();
    // Fresh start when there is no usable history: first detection, or found
    // again while searching (old velocity says nothing anymore).
    const rclcpp::Time arrival = _node.now();

    if (!_has_marker || _state == State::Search) {
      resetFilter(measured_ne, measured_down, stamp, arrival);
      _marker_vel_ne.setZero();
      return;
    }

    // Found again after being lost (Reacquire): the predicted track has had
    // time to drift away from the marker, and pulling it back by alpha
    // would take many frames. Jump to the measurement; keep the velocity,
    // it is still the best guess of how the marker moves. (Arrival time, as
    // for marker_fresh: same clock, so "lost" means the same thing.)
    if ((arrival - _last_marker_time).seconds() > _lost_timeout_s) {
      resetFilter(measured_ne, measured_down, stamp, arrival);
      return;
    }

    const float dt = static_cast<float>((stamp - _last_stamp).seconds());
    if (dt <= 0.f)
      return;

    const Eigen::Vector2f predicted = _marker_ne + _marker_vel_ne * dt;
    const Eigen::Vector2f residual = measured_ne - predicted;

    // Outlier gate: a detection far from where the marker can be is more
    // likely wrong (false detection, bad pose) than the track. Rejected
    // detections don't count as seeing the marker. Several in a row mean
    // the track is what's wrong: start over from the measurement.
    if (residual.norm() > _outlier_distance_m) {
      if (++_outlier_count < kOutliersToReset) {
        RCLCPP_DEBUG(_node.get_logger(),
                     "Detection %.1f m from the track, ignored",
                     residual.norm());
        return;
      }
      RCLCPP_WARN(_node.get_logger(),
                  "%d detections in a row far from the track, restarting it",
                  kOutliersToReset);
      resetFilter(measured_ne, measured_down, stamp, arrival);
      _marker_vel_ne.setZero();
      return;
    }
    _outlier_count = 0;

    _marker_ne = predicted + _filter_alpha * residual;
    _marker_vel_ne += (_filter_beta / dt) * residual;
    _marker_down_ned += kDepthFilterAlpha * (measured_down - _marker_down_ned);

    // A noisy velocity, extrapolated over predict_horizon, could send the
    // drone far off: cap it at what the target can plausibly do.
    const float speed = _marker_vel_ne.norm();
    if (speed > _max_target_speed_m_s) {
      _marker_vel_ne *= _max_target_speed_m_s / speed;
    }

    _last_stamp = stamp;
    _last_marker_time = arrival;
  }

  // Position from a single measurement; velocity is left to the caller.
  void resetFilter(const Eigen::Vector2f &measured_ne, float measured_down,
                   const rclcpp::Time &stamp, const rclcpp::Time &arrival) {
    _marker_ne = measured_ne;
    _marker_down_ned = measured_down;
    _last_stamp = stamp;
    _last_marker_time = arrival;
    _has_marker = true;
    _outlier_count = 0;
  }

  // Estimated marker position now: extrapolated from the last detection,
  // but no further than predict_horizon (the guess gets worse with time).
  Eigen::Vector2f predictedMarker() const {
    const double since_s = (_node.now() - _last_marker_time).seconds();
    const float t = static_cast<float>(std::clamp(since_s, 0.0,
                                                  _predict_horizon_s));
    return _marker_ne + _marker_vel_ne * t;
  }

  // Velocity of predictedMarker(): the filter's velocity, or zero once the
  // prediction has stopped at predict_horizon.
  Eigen::Vector2f predictedVelocity() const {
    const double since_s = (_node.now() - _last_marker_time).seconds();
    return since_s < _predict_horizon_s ? _marker_vel_ne
                                        : Eigen::Vector2f::Zero();
  }

  enum class State { Search, Approach, Reacquire, Descend, Abort, Landed };

  static constexpr float kArrivedRadiusM = 1.0f;
  // Tracking (trajectory setpoint) starts only once the descent to approach
  // altitude is about done, so the goto smoother handles that part.
  static constexpr float kTrackMaxVerticalErrorM = 1.0f;
  // Close enough to a search spiral corner to go on to the next one.
  static constexpr float kSearchCornerRadiusM = 2.0f;
  // Slower than this, the estimated direction of travel is mostly noise:
  // no_backtrack is not applied.
  static constexpr float kMinDirectionSpeedMS = 0.5f;
  // Consecutive outliers after which the track is restarted.
  static constexpr int kOutliersToReset = 5;
  // Smoothing of the marker's depth (per detection).
  static constexpr float kDepthFilterAlpha = 0.2f;
  // Touchdown: body origin closer than this above the marker (x500 resting
  // on its skids: ~0.23 m), vertical speed below kTouchdownSpeedMS for
  // kTouchdownTimeS while commanded down.
  static constexpr float kTouchdownHeightM = 0.4f;
  static constexpr float kTouchdownSpeedMS = 0.15f;
  static constexpr double kTouchdownTimeS = 0.3;
  // Half the platform's width (models/moving_target/model.sdf): a touchdown
  // further from the marker than this missed the platform.
  static constexpr float kPlatformHalfSizeM = 0.75f;

  rclcpp::Node &_node;
  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> _goto_setpoint;
  std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> _local_position;
  std::shared_ptr<px4_ros2::OdometryAttitude> _attitude;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr
      _vehicle_command_pub;
  rclcpp::Subscription<aruco_opencv_msgs::msg::ArucoDetection>::SharedPtr
      _detection_sub;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      _validate_params_handle;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
      _apply_params_handle;
  int64_t _marker_id;

  State _state{State::Search};
  Eigen::Vector2f _search_center_ne{Eigen::Vector2f::Zero()};
  float _search_heading_rad{0.f};
  int _search_corner{0};  // spiral corner flying to

  // Close to the marker: trajectory setpoint with velocity feedforward
  // instead of goto (see flyOverMarker).
  bool _tracking{false};
  float _tracking_heading_rad{0.f};

  // Filter state, horizontal NED (north, east).
  Eigen::Vector2f _marker_ne{Eigen::Vector2f::Zero()};
  Eigen::Vector2f _marker_vel_ne{Eigen::Vector2f::Zero()};
  float _marker_down_ned{0.f};  // marker depth (NED z), smoothed
  rclcpp::Time _last_marker_time;
  bool _has_marker{false};
  int _outlier_count{0};

  bool _arrived{false};
  rclcpp::Time _arrived_time;

  // Landing.
  std::optional<rclcpp::Time> _settled_since;  // within land_start_radius
  std::optional<rclcpp::Time> _contact_since;  // touchdown conditions met
  Eigen::Vector2f _abort_position_ne{Eigen::Vector2f::Zero()};

  rclcpp::Time _last_stamp;

  float _search_altitude_m;
  float _approach_altitude_m;
  float _search_spacing_m;
  float _search_max_radius_m;
  double _lost_timeout_s;
  double _reacquire_wait_s;
  double _predict_horizon_s;
  float _filter_alpha;
  float _filter_beta;
  float _max_target_speed_m_s;
  float _outlier_distance_m;
  float _track_radius_m;
  float _track_gain;
  bool _no_backtrack;
  bool _land;
  float _land_start_radius_m;
  double _land_settle_time_s;
  float _descent_speed_m_s;
  float _land_speed_m_s;
  float _land_slow_height_m;
  float _land_track_gain;
  float _land_abort_radius_m;
  double _land_lost_timeout_s;
  float _land_blind_height_m;
  bool _land_disarm;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<px4_ros2::NodeWithMode<ObjectFollowMode>>(
      "object_follower", true));
  rclcpp::shutdown();
  return 0;
}
