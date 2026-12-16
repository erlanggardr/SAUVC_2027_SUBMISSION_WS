from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="banyu_submission",
                executable="mission_controller",
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare("banyu_submission"), "config", "mission.yaml"]
                    )
                ],
                output="screen",
            )
        ]
    )
