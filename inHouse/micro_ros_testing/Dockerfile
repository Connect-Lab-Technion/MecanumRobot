FROM ros:jazzy-ros-base

# Install colcon and build tools
RUN apt-get update && \
    apt-get install -y \ 
        python3-colcon-common-extensions \ 
        build-essential \ 
        ros-jazzy-std-msgs \ 
    && rm -rf /var/lib/apt/lists/*

# Create workspace directory
WORKDIR /workspace

# Copy package into container
COPY . /workspace/micro_ros_testing

# Build the package
RUN . /opt/ros/jazzy/setup.sh && \
    cd /workspace/micro_ros_testing && \
    colcon build --symlink-install

# Source ROS 2 and workspace setup
ENV ROS_DOMAIN_ID=0
ENV ROS_PACKAGE_PATH=/workspace/micro_ros_testing

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
