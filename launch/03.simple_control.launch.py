from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package="mpc_fundamental",
            executable="command_publisher",
            parameters=[{"target": 5.0}],
            output="screen",
        ),

        Node(
            package="mpc_fundamental",
            executable="controller",
            output="screen",
        ),

        Node(
            package="mpc_fundamental",
            executable="robot_simulator",
            output="screen",
        ),

    ])