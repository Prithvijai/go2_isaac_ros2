# ROS 2 Jazzy (Ubuntu 24.04) + Gazebo Harmonic (ros_gz) + RViz
FROM osrf/ros:jazzy-desktop-full

ARG USERNAME=ubuntu
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy

# C++ dev tools
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo \
        git \
        gdb \
        clang-format \
        bash-completion \
        python3-pip \
        ros-${ROS_DISTRO}-joint-state-publisher \
        ros-${ROS_DISTRO}-joint-state-publisher-gui \
    && rm -rf /var/lib/apt/lists/*

# The Ubuntu 24.04 base image already has user "ubuntu" (UID 1000); give it sudo
RUN echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

USER ${USERNAME}

# Default colcon flags: symlink install + compile_commands.json for IntelliSense
RUN mkdir -p ~/.colcon && printf '%s\n' \
    'build:' \
    '  symlink-install: true' \
    '  cmake-args:' \
    '    - -DCMAKE_BUILD_TYPE=RelWithDebInfo' \
    '    - -DCMAKE_EXPORT_COMPILE_COMMANDS=ON' \
    > ~/.colcon/defaults.yaml

# Source ROS and the workspace overlay (if built) in every shell
RUN echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc \
    && echo '[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash' >> ~/.bashrc \
    && echo 'source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash' >> ~/.bashrc

WORKDIR /home/${USERNAME}/ros2_ws
