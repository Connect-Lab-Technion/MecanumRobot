# micro_ros_testing

This is a ROS 2 Jazzy package template for micro-ROS testing.

## Build
```
colcon build --symlink-install
```

## Run Example Node
```
. install/setup.bash
ros2 run micro_ros_testing example_node
```

## Structure
- `src/example_node.cpp`: Example ROS 2 node implementation
- `include/`: Header files (if needed)
- `CMakeLists.txt`: Build configuration
- `package.xml`: Package manifest
