from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    root = share('edges_bringup')
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    share('slam_toolbox') + '/launch/online_async_launch.py'
                ),
                launch_arguments={
                    'slam_params_file': root + '/config/slam_params.yaml',
                    'use_sim_time': 'true',
                }.items(),
            )
        ]
    )
