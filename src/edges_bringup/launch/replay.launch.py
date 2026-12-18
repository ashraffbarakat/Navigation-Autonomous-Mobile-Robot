"""Replay a named, finalized recording. Leave the drawing open until Ctrl+C."""

from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    path = Path(LaunchConfiguration('csv').perform(context)).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(
            f'Select an existing recording with csv:=/path/to/file.csv: {path}'
        )
    turtle = Node(
        package='turtlesim',
        executable='turtlesim_node',
        output='screen',
        on_exit=Shutdown(reason='Turtlesim closed'),
    )
    player = Node(
        package='turtlesim_replay',
        executable='turtlesim_player',
        parameters=[{'csv_file': str(path), 'use_sim_time': False}],
        output='screen',
    )

    def done(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return [Shutdown(reason='Replay failed. See player error.')]
        return [LogInfo(msg='Replay complete. Press Ctrl+C to close Turtlesim.')]

    return [
        LogInfo(msg=f'Replaying {path}'),
        RegisterEventHandler(OnProcessExit(target_action=player, on_exit=done)),
        turtle,
        player,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('csv'),
            DeclareLaunchArgument('domain', default_value='66'),
            SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain')),
            SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
            OpaqueFunction(function=start),
        ]
    )
