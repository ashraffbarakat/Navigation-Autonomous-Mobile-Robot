"""Start the navigation servers only after localization."""

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, LogInfo
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    gate = Node(
        package='edges_bringup',
        executable='wait_tf.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share('nav2_bringup') + '/launch/navigation_launch.py'
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'use_composition': 'False',
            'params_file': share('edges_bringup') + '/config/nav2_params.yaml',
        }.items(),
    )

    def ready(event, context):
        if context.is_shutdown:
            return []
        return (
            [nav]
            if event.returncode == 0
            else [LogInfo(msg='Localization unavailable')]
        )

    return LaunchDescription(
        [RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=ready)), gate]
    )
