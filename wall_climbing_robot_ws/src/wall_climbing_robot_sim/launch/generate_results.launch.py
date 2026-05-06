from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="wall_climbing_robot_sim",
            executable="result_plotter",
            name="result_plotter",
            output="screen",
        ),
    ])
