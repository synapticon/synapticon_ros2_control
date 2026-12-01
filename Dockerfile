# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Synapticon GmbH
# Copyright (c) 2026 b-robotized GmbH
#
# Image with this repository built on ROS 2 Jazzy: the mocks and the SOEM HAL, without the IgH master.
# Build it from the repository root: docker build -t synapticon_ros2_control .

ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}

ARG ROS_DISTRO
SHELL ["/bin/bash", "-c"]
WORKDIR /ws

# The source dependencies first, so that a source change does not import them again.
COPY synapticon_ros2_control.repos src/synapticon_ros2_control/
RUN vcs import src < src/synapticon_ros2_control/synapticon_ros2_control.repos
COPY . src/synapticon_ros2_control/
# ros2controlcli provides the `ros2 control` commands the documentation uses.
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" -r -y \
    && apt-get install -y --no-install-recommends "ros-${ROS_DISTRO}-ros2controlcli" \
    && rm -rf /var/lib/apt/lists/*

RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# The base image's entrypoint sources ROS. Interactive shells also get the workspace.
RUN sed -i 's|^exec "\$@"|source /ws/install/setup.bash\nexec "$@"|' /ros_entrypoint.sh \
    && echo "source /ws/install/setup.bash" >> /root/.bashrc
# docker stop sends SIGINT, which shuts the stack down like Ctrl-C. Its default SIGTERM ends it without a shutdown.
STOPSIGNAL SIGINT
CMD ["bash"]
