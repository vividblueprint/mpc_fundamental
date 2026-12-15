from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package="mpc_tutorials",
            executable="command_publisher",
            parameters=[{"target": 5.0}],
            output="screen",
        ),

        Node(
            package="mpc_tutorials",
            executable="controller",
            output="screen",
        ),

        Node(
            package="mpc_tutorials",
            executable="robot_simulator",
            output="screen",
        ),

    ])