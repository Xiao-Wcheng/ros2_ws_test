from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_arm_control = LaunchConfiguration('use_arm_control')
    use_robot_collision = LaunchConfiguration('use_robot_collision')
    binding_tip_xyz = LaunchConfiguration('binding_tip_xyz')
    calibration_file = LaunchConfiguration('calibration_file')

    xacro_file = PathJoinSubstitution([
        FindPackageShare('robot_description'),
        'urdf',
        'robot.urdf.xacro',
    ])
    controllers_file = PathJoinSubstitution([
        FindPackageShare('robot_description'),
        'config',
        'arm_controllers.yaml',
    ])

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file,
            ' use_arm_control:=', use_arm_control,
            ' use_robot_collision:=', use_robot_collision,
            ' controllers_file:=', controllers_file,
            ' calibration_file:="', calibration_file, '"',
            " binding_tip_xyz:='", binding_tip_xyz, "'",
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    # When ros2_control is disabled, publish zero-valued movable joints so the
    # complete wheel, binding-mechanism, and arm TF tree remains available.
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        condition=UnlessCondition(use_arm_control),
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'binding_robot',
            '-x', '0.375',
            '-y', '0.3',
            '-z', '0.315',
            '-Y', '0.0',
        ],
        output='screen',
    )

    lidar_self_filter = Node(
        package='robot_sensors',
        executable='lidar_self_filter.py',
        name='lidar_self_filter',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/scan_raw',
            'output_topic': '/scan',
            'blocked_angle_min_rad': -1.80,
            'blocked_angle_max_rad': -1.20,
            'self_range_max_m': 0.90,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use Gazebo /clock for ROS timestamps.',
        ),
        DeclareLaunchArgument(
            'use_arm_control',
            default_value='false',
            description='Load gazebo_ros2_control for the six-axis arm.',
        ),
        DeclareLaunchArgument(
            'use_robot_collision',
            default_value='false',
            description='Enable approximate diagnostic collision geometry.',
        ),
        DeclareLaunchArgument(
            'calibration_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('robot_description'), 'config', 'assembly_calibration.yaml',
            ]),
            description='Absolute path to the assembly calibration YAML.',
        ),
        DeclareLaunchArgument(
            'binding_tip_xyz',
            default_value='0 0 0.04283384783412',
            description='Mechanical tip XYZ in binding_gun_link, in metres (CAD default).',
        ),
        robot_state_publisher,
        joint_state_publisher,
        spawn_robot,
        lidar_self_filter,
    ])
