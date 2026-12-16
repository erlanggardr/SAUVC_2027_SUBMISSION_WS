"""Launch MAVROS, gate the mission node on preflight, and wait for operator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("banyu_submission")
    fcu_url = LaunchConfiguration("fcu_url")
    mission_config = LaunchConfiguration("mission_config")
    mavros = Node(
        package="mavros",
        executable="mavros_node",
        output="screen",
        parameters=[
            PathJoinSubstitution([share, "config", "mavros.yaml"]),
            {
                "fcu_url": fcu_url,
                "gcs_url": "",
                "system_id": 255,
                "component_id": 240,
                "use_sim_time": False,
            },
        ],
    )
    preflight = Node(
        package="banyu_submission",
        executable="preflight.py",
        output="screen",
    )
    mission = Node(
        package="banyu_submission",
        executable="mission_controller",
        parameters=[mission_config, {"use_sim_time": False}],
        output="screen",
    )

    def after_preflight(event, context):
        if event.returncode != 0:
            return [Shutdown(reason="Hardware preflight failed; mission not launched")]
        return [mission]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "fcu_url", description="Explicit MAVROS URL for the physical Navigator"
            ),
            DeclareLaunchArgument(
                "mission_config",
                default_value=PathJoinSubstitution([share, "config", "hardware.yaml"]),
                description="Calibrated hardware mission parameter file",
            ),
            RegisterEventHandler(
                OnProcessExit(target_action=preflight, on_exit=after_preflight)
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=mavros, on_exit=[Shutdown(reason="MAVROS exited")]
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=mission,
                    on_exit=[Shutdown(reason="Mission node exited")],
                )
            ),
            mavros,
            preflight,
        ]
    )
