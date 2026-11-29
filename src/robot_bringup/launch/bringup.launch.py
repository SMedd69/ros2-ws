from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription
)

from launch.conditions import IfCondition

from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node

from launch_ros.substitutions import FindPackageShare

from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Global configuration.
    launch_all = LaunchConfiguration('all')

    use_sim_time = LaunchConfiguration('use_sim_time')

    # Component configuration.
    simulation = LaunchConfiguration('simulation')
    locomotion = LaunchConfiguration('locomotion')
    odometry = LaunchConfiguration('odometry')
    imu = LaunchConfiguration('imu')
    localization = LaunchConfiguration('localization')
    evaluation = LaunchConfiguration('evaluation')

    # Evaluation configuration.
    report_interval = LaunchConfiguration(
        'report_interval'
    )

    minimum_linear_rmse = LaunchConfiguration(
        'minimum_linear_rmse'
    )

    minimum_angular_rmse = LaunchConfiguration(
        'minimum_angular_rmse'
    )

    # Shared ROS2 parameters.
    common_parameters = {
        'use_sim_time': ParameterValue(
            use_sim_time,
            value_type=bool
        )
    }

    # Launch arguments.
    arguments = [

        DeclareLaunchArgument(
            'all',
            default_value='true',
            choices=['true', 'false'],
            description='Enable all components by default'
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use simulation clock'
        ),

        DeclareLaunchArgument(
            'simulation',
            default_value=launch_all,
            choices=['true', 'false'],
            description='Launch Gazebo simulation'
        ),

        DeclareLaunchArgument(
            'locomotion',
            default_value=launch_all,
            choices=['true', 'false'],
            description='Launch locomotion node'
        ),

        DeclareLaunchArgument(
            'odometry',
            default_value=launch_all,
            choices=['true', 'false'],
            description='Launch odometry node'
        ),

        DeclareLaunchArgument(
            'imu',
            default_value=launch_all,
            choices=['true', 'false'],
            description='Launch IMU node'
        ),

        DeclareLaunchArgument(
            'localization',
            default_value=launch_all,
            choices=['true', 'false'],
            description='Launch localization node'
        ),

        DeclareLaunchArgument(
            'evaluation',
            default_value=launch_all,
            choices=['true', 'false'],
            description='Launch evaluation node'
        ),

        DeclareLaunchArgument(
            'report_interval',
            default_value='5.0',
            description='Evaluation report interval'
        ),

        DeclareLaunchArgument(
            'minimum_linear_rmse',
            default_value='0.0001',
            description='Minimum linear reference RMSE'
        ),

        DeclareLaunchArgument(
            'minimum_angular_rmse',
            default_value='0.0001',
            description='Minimum angular reference RMSE'
        )
    ]

    # Gazebo simulation.
    simulation_launch = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('robot_simulation'),
                'launch',
                'simulation.launch.py'
            ])
        ),

        condition=IfCondition(simulation)
    )

    # Differential drive.
    differential_drive_node = Node(
        package='robot_locomotion',
        executable='differential_drive_node',
        name='differential_drive_node',
        output='screen',
        parameters=[common_parameters],
        condition=IfCondition(locomotion)
    )

    # Odometry.
    odometry_node = Node(
        package='robot_localization',
        executable='odometry_node',
        name='odometry_node',
        output='screen',
        parameters=[common_parameters],
        condition=IfCondition(odometry)
    )

    # IMU.
    imu_node = Node(
        package='robot_localization',
        executable='imu_node',
        name='imu_node',
        output='screen',
        parameters=[common_parameters],
        condition=IfCondition(imu)
    )

    # Localization.
    localization_node = Node(
        package='robot_localization',
        executable='localization_node',
        name='localization_node',
        output='screen',
        parameters=[common_parameters],
        condition=IfCondition(localization)
    )

    # Evaluation.
    evaluation_node = Node(
        package='robot_evaluation',
        executable='evaluation_node',
        name='evaluation_node',
        output='screen',

        parameters=[
            common_parameters,
            {
                'report_interval': ParameterValue(
                    report_interval,
                    value_type=float
                ),

                'minimum_linear_rmse': ParameterValue(
                    minimum_linear_rmse,
                    value_type=float
                ),

                'minimum_angular_rmse': ParameterValue(
                    minimum_angular_rmse,
                    value_type=float
                )
            }
        ],

        condition=IfCondition(evaluation)
    )

    return LaunchDescription(
        arguments + [
            simulation_launch,
            differential_drive_node,
            odometry_node,
            imu_node,
            localization_node,
            evaluation_node
        ]
    )