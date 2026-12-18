from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    share('nav2_bringup') + '/launch/rviz_launch.py'
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'rviz_config': share('edges_bringup') + '/config/edges.rviz',
                }.items(),
            )
        ]
    )
