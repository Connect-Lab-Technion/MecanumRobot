#!/bin/bash
# Build and start the ROS 2 Jazzy dev container
set -e
IMAGE_NAME=micro_ros_testing
CONTAINER_NAME=micro_ros_testing-dev

# Build Docker image
sudo docker build -t $IMAGE_NAME .

# Run container with bind mount for source code
sudo docker run -it --rm --net=host --name $CONTAINER_NAME -v $(pwd):/workspace/micro_ros_testing $IMAGE_NAME
