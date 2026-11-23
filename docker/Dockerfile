FROM osrf/ros:jazzy-desktop-full

ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

ARG DEBIAN_FRONTEND=noninteractive

# PX4, px4_msgs and px4-ros2-interface-lib must match: the interface lib
# checks the message set against PX4 when an external mode registers.
# Bump all three together.
ARG PX4_VERSION=v1.17.0
ARG PX4_MSGS_REF=v1.17.0
ARG PX4_ROS2_LIB_REF=release/1.17
ARG XRCE_AGENT_VERSION=v2.4.3

ENV NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    # Gazebo's GUI (Ogre2) needs GLX, so it always goes through X11 / XWayland.
    QT_QPA_PLATFORM=xcb

RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    bash-completion \
    ca-certificates \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# --- PX4 SITL ---------------------------------------------------------------
USER ubuntu
WORKDIR /home/ubuntu/px4
RUN git clone --depth 1 --branch ${PX4_VERSION} \
    --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git

WORKDIR /home/ubuntu/px4/PX4-Autopilot
# PX4's setup pip-installs its Python deps system-wide. Keep numpy < 2:
# pip can't replace Ubuntu's apt-installed numpy 1.26, and ROS (cv_bridge,
# python3-opencv) is built against numpy 1.x anyway.
USER root
RUN echo 'numpy<2' > /tmp/pip-constraints.txt \
    && RUNS_IN_DOCKER=true PIP_CONSTRAINT=/tmp/pip-constraints.txt \
    bash Tools/setup/ubuntu.sh --no-nuttx \
    && rm -rf /var/lib/apt/lists/* /tmp/pip-constraints.txt

USER ubuntu
RUN make px4_sitl

# --- ROS 2 underlay: px4_msgs, interface lib, XRCE-DDS agent ----------------
WORKDIR /home/ubuntu/px4/ros2_px4_ws/src
RUN git clone --depth 1 --branch ${PX4_MSGS_REF} https://github.com/PX4/px4_msgs.git \
    && git clone --depth 1 --branch ${PX4_ROS2_LIB_REF} https://github.com/Auterion/px4-ros2-interface-lib.git \
    && git clone --depth 1 --branch ${XRCE_AGENT_VERSION} https://github.com/eProsima/Micro-XRCE-DDS-Agent.git

USER root
RUN apt-get update \
    && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /home/ubuntu/px4/ros2_px4_ws/src --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*

USER ubuntu
WORKDIR /home/ubuntu/px4/ros2_px4_ws
RUN bash -c '. /opt/ros/jazzy/setup.bash \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF'

# --- Project dependencies ---------
USER root
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-image \
    ros-jazzy-cv-bridge \
    python3-opencv \
    clangd \
    && rm -rf /var/lib/apt/lists/*

USER ubuntu
# PX4 loads GstCameraSystem into the Gazebo server for every camera. It
# streams video over UDP for QGroundControl and, with nothing consuming the
# stream, keeps every frame: ~100 MB/s until the server is OOM-killed.
# The camera image still reaches ROS through the regular gz topic.
RUN sed -i '/GstCameraSystem/d' \
    /home/ubuntu/px4/PX4-Autopilot/src/modules/simulation/gz_bridge/server.config

# Allow arming without a ground station (no QGroundControl here). The x500
# airframe sets NAV_DLL_ACT's default to 2 (RTL on GCS loss), which makes the
# "No connection to the GCS" arming check fail. A PX4_PARAM_ env var can't
# override it: it's applied before the airframe changes the default. The
# airframe's .post script runs after everything else.
RUN echo 'param set NAV_DLL_ACT 0' > \
    /home/ubuntu/px4/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/4014_gz_x500_mono_cam_down.post

RUN { echo 'source /opt/ros/jazzy/setup.bash'; \
    echo 'source /home/ubuntu/px4/ros2_px4_ws/install/setup.bash'; \
    echo 'WS=/home/ubuntu/ros2_ws'; \
    echo '[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"'; \
    } >> /home/ubuntu/.bashrc

WORKDIR /home/ubuntu/ros2_ws
CMD ["bash"]
