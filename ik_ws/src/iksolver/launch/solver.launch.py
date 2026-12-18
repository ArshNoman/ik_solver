from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    iksolver_share = FindPackageShare('iksolver')

    urdf = LaunchConfiguration('urdf')
    solver_params = LaunchConfiguration('solver_params')
    link_params = LaunchConfiguration('link_params')
    joint_states_topic = LaunchConfiguration('joint_states_topic')
    ik_service = LaunchConfiguration('ik_service')
    servo_topic = LaunchConfiguration('servo_topic')

    robot_description = ParameterValue(Command(['xacro ', urdf]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        condition=IfCondition(LaunchConfiguration('publish_robot_state')),
        parameters=[{'robot_description': robot_description}],
        remappings=[('joint_states', joint_states_topic)],
    )

    solver_node = Node(
        package='iksolver',
        executable='solver',
        output='screen',
        parameters=[solver_params],
        remappings=[
            ('ik_floats', ik_service),
            ('joint_states', joint_states_topic),
        ],
    )

    link_node = Node(
        package='iksolver',
        executable='link',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_link')),
        parameters=[link_params],
        remappings=[('servo_us', servo_topic)],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'urdf',
            default_value=PathJoinSubstitution([iksolver_share, 'urdf', 'learm.urdf.xacro']),
        ),
        DeclareLaunchArgument(
            'solver_params',
            default_value=PathJoinSubstitution([iksolver_share, 'config', 'solver_params.yaml']),
        ),
        DeclareLaunchArgument(
            'link_params',
            default_value=PathJoinSubstitution([iksolver_share, 'config', 'link_params.yaml']),
        ),
        DeclareLaunchArgument('publish_robot_state', default_value='true'),
        DeclareLaunchArgument('start_link', default_value='true'),
        DeclareLaunchArgument('joint_states_topic', default_value='joint_states'),
        DeclareLaunchArgument('ik_service', default_value='ik_floats'),
        DeclareLaunchArgument('servo_topic', default_value='servo_us'),
        robot_state_publisher,
        solver_node,
        link_node,
    ])
