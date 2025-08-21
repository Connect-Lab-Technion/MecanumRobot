from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='micro_ros_testing',
            executable='led_publisher_node',
            name='led_publisher_node',
            output='screen'
        )
    ])
