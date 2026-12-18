"""One isolated EDGES simulation, manually localized in RViz."""

from datetime import datetime
from pathlib import Path
import socket
import uuid

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

ROOT = Path(share('edges_bringup'))


def include(package, filename, **args):
    source = PythonLaunchDescriptionSource(share(package) + '/launch/' + filename)
    return IncludeLaunchDescription(source, launch_arguments=args.items())


def setup(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    def enabled(key):
        return IfCondition(LaunchConfiguration(key)).evaluate(context)

    domain = str(int(value('domain')))
    if not 0 <= int(domain) <= 101:
        raise ValueError('Choose a ROS domain between 0 and 101')
    lock = socket.socket(socket.AF_UNIX)
    try:
        lock.bind('\0edges-project-' + domain)
    except OSError as exc:
        raise RuntimeError(
            'Another EDGES launch already owns domain ' + domain
        ) from exc
    context.extend_globals({'edges_domain_lock': lock})
    partition = 'edges_' + domain + '_' + uuid.uuid4().hex
    map_file = Path(value('map')).expanduser().resolve(strict=True)
    recording = Path(
        value('record_dir')
    ).expanduser().resolve() / datetime.now().strftime('edges-%Y%m%d-%H%M%S-%f.csv')
    check = Node(
        package='edges_bringup',
        executable='session.py',
        arguments=['--check'],
        output='screen',
    )
    params = RewrittenYaml(
        source_file=str(ROOT / 'config/nav2_params.yaml'),
        param_rewrites={'set_initial_pose': 'false'},
        convert_types=True,
    )

    def start(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError('ROS preflight failed. No simulation started.')
        actions = [
            include(
                'edges_description',
                'edges_gazebo.launch.py',
                gz_flags='-r'
                if enabled('gazebo_gui')
                else '-r -s --headless-rendering',
            ),
            include(
                'nav2_bringup',
                'localization_launch.py',
                map=str(map_file),
                params_file=params,
                use_sim_time='true',
                use_composition='False',
            ),
            Node(
                package='edges_bringup',
                executable='session.py',
                output='screen',
                parameters=[{'use_sim_time': True}],
                on_exit=Shutdown(reason='Session ended'),
            ),
            include('edges_bringup', 'navigation.launch.py'),
        ]
        if enabled('rviz'):
            actions.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    output='screen',
                    arguments=['-d', str(ROOT / 'config/complete.rviz')],
                    parameters=[{'use_sim_time': True}],
                )
            )
        if enabled('dashboard'):
            actions.append(
                Node(
                    package='navigation_dashboard',
                    executable='dashboard',
                    parameters=[{'use_sim_time': True}],
                    output='screen',
                )
            )
        if enabled('record'):
            actions += [
                LogInfo(
                    msg=f'Replay after Ctrl+C: ros2 launch edges_bringup replay.launch.py domain:={domain} csv:="{recording}"'
                ),
                Node(
                    package='path_recorder',
                    executable='path_to_csv_recorder',
                    parameters=[{'use_sim_time': True, 'output_file': str(recording)}],
                    output='screen',
                    on_exit=Shutdown(reason='Recorder exited'),
                ),
            ]
        return actions

    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GZ_PARTITION', partition),
        LogInfo(
            msg=f'EDGES domain={domain} discovery=LOCALHOST GZ_PARTITION={partition}'
        ),
        RegisterEventHandler(OnProcessExit(target_action=check, on_exit=start)),
        check,
    ]


def generate_launch_description():
    defaults = dict(
        domain='66',
        gazebo_gui='true',
        rviz='true',
        dashboard='true',
        record='true',
        record_dir=str(Path.home() / 'modeling_ws/recordings'),
        map=str(ROOT / 'maps/maze_map.yaml'),
    )
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
