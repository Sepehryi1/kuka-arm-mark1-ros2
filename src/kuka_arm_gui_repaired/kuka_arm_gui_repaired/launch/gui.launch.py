from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='kuka_arm_gui_repaired',
            executable='kuka_arm_gui_repaired',
            name='kuka_arm_gui_repaired',
            output='screen',
            parameters=[{'use_sim_time': True}],
        )
    ])
