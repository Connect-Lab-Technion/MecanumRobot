#!/bin/bash
# Stop and remove the ROS 2 Jazzy dev container
CONTAINER_NAME=micro_ros_testing-dev

sudo docker stop $CONTAINER_NAME || true
sudo docker rm $CONTAINER_NAME || true
