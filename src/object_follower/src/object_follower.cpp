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

#include <Eigen/Core>
#include <algorithm>
#include <aruco_opencv_msgs/msg/aruco_detection.hpp>
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/node_with_mode.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/utils/geometry.hpp>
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
    _local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
    _attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);

    node.declare_parameter("search_altitude", 10.0);
    node.declare_parameter("approach_altitude", 2.5);
    node.declare_parameter("search_yaw_rate", 0.3);
    node.declare_parameter("lost_timeout", 3.0);
    node.declare_parameter("reacquire_wait", 3.0);
    node.declare_parameter("marker_id", 0);
    node.declare_parameter("predict_horizon", 4.0);
    node.declare_parameter("filter_alpha", 0.3);
    node.declare_parameter("filter_beta", 0.05);
    loadParameters();

    // All parameters can be changed at runtime (ros2 param set): bad values
    // are rejected, accepted ones take effect on the next setpoint update.
    _validate_params_handle = node.add_on_set_parameters_callback(
        [](const std::vector<rclcpp::Parameter> &params) {
          return validateParameters(params);
        });
    _apply_params_handle = node.add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params) {
          loadParameters();
          for (const auto &p : params) {
            RCLCPP_INFO(_node.get_logger(), "Parameter %s = %s",
                        p.get_name().c_str(), p.value_to_string().c_str());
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
    _state = State::Search;
    _search_center_ned = _local_position->positionNed();
    _search_heading_rad = _local_position->heading();
    RCLCPP_INFO(_node.get_logger(), "Activated, searching");
  }

  void onDeactivate() override {}

  void updateSetpoint(float dt_s) override {
    const bool marker_fresh =
        _has_marker &&
        (_node.now() - _last_marker_time).seconds() < _lost_timeout_s;

    switch (_state) {
    case State::Search: {
      // TODO: real search pattern (spiral / lawnmower). For now: climb and
      // rotate in place. With a downward camera, altitude is what widens
      // the view.
      _search_heading_rad =
          px4_ros2::wrapPi(_search_heading_rad + _search_yaw_rate_rad_s * dt_s);
      const Eigen::Vector3f target{_search_center_ned.x(),
                                   _search_center_ned.y(), -_search_altitude_m};
      _goto_setpoint->update(target, _search_heading_rad);

      if (marker_fresh) {
        RCLCPP_INFO(_node.get_logger(), "Marker found, approaching");
        _state = State::Approach;
      }
    } break;

    case State::Approach: {
      // Fly over the estimated marker position. Re-targeting on every
      // update is what makes this follow a moving marker; the prediction
      // also makes up for the time since the last detection.
      const Eigen::Vector2f marker = predictedMarker();
      const Eigen::Vector3f target{marker.x(), marker.y(),
                                   -_approach_altitude_m};
      _goto_setpoint->update(target);

      if (!marker_fresh) {
        RCLCPP_WARN(_node.get_logger(),
                    "Marker lost, flying to its predicted position "
                    "(velocity %.2f, %.2f m/s)",
                    _marker_vel_ne.x(), _marker_vel_ne.y());
        _arrived = false;
        _state = State::Reacquire;
      }
    } break;

    case State::Reacquire: {
      // Same setpoint as Approach: no new detections, so the target moves
      // along the predicted track, then stops after predict_horizon. Wait
      // there a little before giving up.
      const Eigen::Vector2f marker = predictedMarker();
      const Eigen::Vector3f target{marker.x(), marker.y(),
                                   -_approach_altitude_m};
      _goto_setpoint->update(target);

      if (marker_fresh) {
        RCLCPP_INFO(_node.get_logger(), "Marker found again, following");
        _state = State::Approach;
        break;
      }

      // Only count arrival once the prediction has stopped moving, otherwise
      // the wait could start (and run out) while still chasing the track.
      const bool prediction_done =
          (_node.now() - _last_marker_time).seconds() >= _predict_horizon_s;
      const Eigen::Vector3f position = _local_position->positionNed();
      if (!_arrived && prediction_done &&
          (position - target).head<2>().norm() < kArrivedRadiusM) {
        _arrived = true;
        _arrived_time = _node.now();
      }
      if (_arrived &&
          (_node.now() - _arrived_time).seconds() > _reacquire_wait_s) {
        RCLCPP_WARN(_node.get_logger(),
                    "Marker not at its predicted position, searching");
        _search_center_ned = {marker.x(), marker.y(), 0.f};
        _search_heading_rad = _local_position->heading();
        _state = State::Search;
      }
    } break;
    }
  }

private:
  void loadParameters() {
    _search_altitude_m = _node.get_parameter("search_altitude").as_double();
    _approach_altitude_m =
        _node.get_parameter("approach_altitude").as_double();
    _search_yaw_rate_rad_s =
        _node.get_parameter("search_yaw_rate").as_double();
    _lost_timeout_s = _node.get_parameter("lost_timeout").as_double();
    _reacquire_wait_s = _node.get_parameter("reacquire_wait").as_double();
    _marker_id = _node.get_parameter("marker_id").as_int();
    _predict_horizon_s = _node.get_parameter("predict_horizon").as_double();
    _filter_alpha = _node.get_parameter("filter_alpha").as_double();
    _filter_beta = _node.get_parameter("filter_beta").as_double();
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
      if ((name == "search_altitude" || name == "approach_altitude") &&
          v <= 0.0) {
        result.reason = name + " must be > 0";
      } else if ((name == "lost_timeout" || name == "reacquire_wait" ||
                  name == "predict_horizon") &&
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
    for (const auto &marker : msg.markers) {
      if (marker.marker_id == _marker_id) {
        onMarker(marker.pose);
        return;
      }
    }
  }

  void onMarker(const geometry_msgs::msg::Pose &pose) {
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
    updateFilter(marker_ned.head<2>(), _node.now());
  }

  // Alpha-beta filter: predict with constant velocity, then pull position
  // and velocity towards the measurement. Bigger alpha/beta = trusts
  // detections more (faster reaction, noisier velocity).
  void updateFilter(const Eigen::Vector2f &measured_ne,
                    const rclcpp::Time &now) {
    // Fresh start when there is no usable history: first detection, or found
    // again while searching (old velocity says nothing anymore).
    if (!_has_marker || _state == State::Search) {
      _marker_ne = measured_ne;
      _marker_vel_ne.setZero();
      _last_marker_time = now;
      _has_marker = true;
      return;
    }

    const float dt = static_cast<float>((now - _last_marker_time).seconds());
    const Eigen::Vector2f predicted = _marker_ne + _marker_vel_ne * dt;
    const Eigen::Vector2f residual = measured_ne - predicted;

    _marker_ne = predicted + _filter_alpha * residual;
    if (dt > kMinFilterDtS) {
      _marker_vel_ne += (_filter_beta / dt) * residual;
    }
    _last_marker_time = now;
  }

  // Estimated marker position now: extrapolated from the last detection,
  // but no further than predict_horizon (the guess gets worse with time).
  Eigen::Vector2f predictedMarker() const {
    const double since_s = (_node.now() - _last_marker_time).seconds();
    const float t = static_cast<float>(std::clamp(since_s, 0.0,
                                                  _predict_horizon_s));
    return _marker_ne + _marker_vel_ne * t;
  }

  enum class State { Search, Approach, Reacquire };

  static constexpr float kArrivedRadiusM = 1.0f;
  static constexpr float kMinFilterDtS = 1e-3f;

  rclcpp::Node &_node;
  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> _goto_setpoint;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> _local_position;
  std::shared_ptr<px4_ros2::OdometryAttitude> _attitude;
  rclcpp::Subscription<aruco_opencv_msgs::msg::ArucoDetection>::SharedPtr
      _detection_sub;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      _validate_params_handle;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
      _apply_params_handle;
  int64_t _marker_id;

  State _state{State::Search};
  Eigen::Vector3f _search_center_ned{Eigen::Vector3f::Zero()};
  float _search_heading_rad{0.f};

  // Filter state, horizontal NED (north, east).
  Eigen::Vector2f _marker_ne{Eigen::Vector2f::Zero()};
  Eigen::Vector2f _marker_vel_ne{Eigen::Vector2f::Zero()};
  rclcpp::Time _last_marker_time;
  bool _has_marker{false};

  bool _arrived{false};
  rclcpp::Time _arrived_time;

  float _search_altitude_m;
  float _approach_altitude_m;
  float _search_yaw_rate_rad_s;
  double _lost_timeout_s;
  double _reacquire_wait_s;
  double _predict_horizon_s;
  float _filter_alpha;
  float _filter_beta;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<px4_ros2::NodeWithMode<ObjectFollowMode>>(
      "object_follower", true));
  rclcpp::shutdown();
  return 0;
}
