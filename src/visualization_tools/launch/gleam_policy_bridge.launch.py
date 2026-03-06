from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ckpt_path = LaunchConfiguration("ckpt_path")
    gleam_repo = LaunchConfiguration("gleam_repo")
    device = LaunchConfiguration("device")
    speed = LaunchConfiguration("speed")
    publish_hz = LaunchConfiguration("publish_hz")
    waypoint_step_m = LaunchConfiguration("waypoint_step_m")

    return LaunchDescription(
        [
            DeclareLaunchArgument("ckpt_path", default_value="", description="Absolute path to GLEAM checkpoint zip"),
            DeclareLaunchArgument("gleam_repo", default_value="/home/lzz/GLEAM", description="Path to GLEAM repo"),
            DeclareLaunchArgument("device", default_value="cpu", description="Torch device, e.g. cpu or cuda:0"),
            DeclareLaunchArgument("speed", default_value="1.0", description="Published /speed value"),
            DeclareLaunchArgument("publish_hz", default_value="5.0", description="Policy control frequency"),
            DeclareLaunchArgument("waypoint_step_m", default_value="2.0", description="Action-to-waypoint scale in meters"),
            Node(
                package="visualization_tools",
                executable="gleam_policy_bridge.py",
                name="gleam_policy_bridge",
                output="screen",
                parameters=[
                    {
                        "ckpt_path": ckpt_path,
                        "gleam_repo": gleam_repo,
                        "device": device,
                        "speed": speed,
                        "publish_hz": publish_hz,
                        "waypoint_step_m": waypoint_step_m,
                    }
                ],
            ),
        ]
    )
