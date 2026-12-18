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
                    share('nav2_bringup') + '/launch/localization_launch.py'
                ),
                launch_arguments={
                    'params_file': root + '/config/nav2_params.yaml',
                    'map': root + '/maps/maze_map.yaml',
                    'use_sim_time': 'true',
                    'use_composition': 'False',
                }.items(),
            )
        ]
    )
