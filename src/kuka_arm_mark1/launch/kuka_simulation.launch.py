
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, Command, FindExecutable

from launch_ros.actions import Node


def generate_launch_description():

    model_share = get_package_share_directory('kuka_arm_mark1')
    gazebo_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(
        model_share,
        'urdf',
        'kuka_arm_mark1_sim.urdf.xacro'
    )

    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' sim_mode:=true'
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gz_sim.launch.py')
    ),
        launch_arguments={
            'gz_args': '-r empty.sdf'
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'empty',
            '-topic', '/robot_description',
            '-name', 'kuka_arm_mark1',
            '-z', '0.05'
        ],
        output='screen'
    )
    
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--param-file',
            os.path.join(model_share, 'config', 'ros2_controllers.yaml')
        ],
        output='screen'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    return LaunchDescription([

        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
	    value=os.path.dirname(model_share) + ':' +
		  os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    ),

        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz'
    ),

        gazebo,
        robot_state_publisher,
        clock_bridge,

        TimerAction(
            period=5.0,
            actions=[
                spawn_robot,
                TimerAction(
                    period=8.0,
                    actions=[
                        joint_state_broadcaster_spawner,
                        TimerAction(
                            period=3.0,
                            actions=[arm_controller_spawner]
                        )
                    ]
                )
            ]
        ),

        rviz
    ])

