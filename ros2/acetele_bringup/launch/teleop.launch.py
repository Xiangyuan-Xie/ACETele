"""Only the installed CLI starts devices. No implicit hardware profile."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _start(context):
    args = ["acetele", "run", "--config", LaunchConfiguration("config").perform(context)]
    if LaunchConfiguration("web").perform(context) == "true":
        args.append("--web")
    return [ExecuteProcess(cmd=args, output="screen")]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config"),
            DeclareLaunchArgument("web", default_value="false", choices=["true", "false"]),
            OpaqueFunction(function=_start),
        ]
    )
