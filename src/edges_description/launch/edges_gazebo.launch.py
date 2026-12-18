import shlex
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    Shutdown,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    urdf_file = PathJoinSubstitution(
        [FindPackageShare('edges_description'), 'urdf', 'edges_mobile_robot.xacro']
    )

    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    start_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    def simulator(context):
        flags = shlex.split(LaunchConfiguration('gz_flags').perform(context))
        gui = '-s' not in flags
        world = PathJoinSubstitution(
            [FindPackageShare('edges_description'), 'worlds', 'obstacle_world.sdf']
        )
        # A combined gz sim forks a detached server. Own each process directly.
        server = ExecuteProcess(
            cmd=['gz', 'sim', '-s', *[x for x in flags if x != '-s'], world],
            name='edges_server',
            output='screen',
            on_exit=Shutdown(reason='Gazebo server exited'),
        )
        actions = [server]
        if gui:
            actions.append(
                ExecuteProcess(
                    cmd=['gz', 'sim', '-g'], name='edges_gui', output='screen'
                )
            )
        return actions

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world',
            'empty',
            '-topic',
            '/robot_description',
            '-name',
            'edges_robot',
        ],
        output='screen',
    )

    def spawned(event, context):
        if event.returncode and not context.is_shutdown:
            return [Shutdown(reason='EDGES spawn failed')]

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        output='screen',
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('gz_flags', default_value='-r'),
            start_robot_state_publisher,
            OpaqueFunction(function=simulator),
            RegisterEventHandler(
                OnProcessExit(target_action=spawn_robot, on_exit=spawned)
            ),
            spawn_robot,
            bridge,
        ]
    )
