# Kestrel AMR development image: ROS 2 Jazzy + every dependency of the workspace, prebuilt.
#   docker build -f docker/Dockerfile -t kestrel-amr .
#   docker run -it --rm kestrel-amr
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}
ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO} \
    DEBIAN_FRONTEND=noninteractive \
    ROS_DOMAIN_ID=7
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Developer tools
RUN apt-get update && apt-get install -y --no-install-recommends \
      git python3-colcon-common-extensions python3-colcon-clean python3-pip \
      ros-${ROS_DISTRO}-rviz2 ros-${ROS_DISTRO}-xacro \
    && rm -rf /var/lib/apt/lists/*

# Workspace dependencies, resolved by rosdep from every package.xml
WORKDIR /kestrel/ros2_ws
COPY ros2_ws/src ./src
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths src --ignore-src -y -r \
    && rm -rf /var/lib/apt/lists/*

# Build
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# Every command (interactive or not) runs with ROS and the workspace sourced.
COPY docker/entrypoint.sh /kestrel_entrypoint.sh
RUN chmod +x /kestrel_entrypoint.sh \
    && printf 'source /opt/ros/%s/setup.bash\nsource /kestrel/ros2_ws/install/setup.bash\n' "${ROS_DISTRO}" >> /root/.bashrc
ENTRYPOINT ["/kestrel_entrypoint.sh"]
CMD ["bash"]
