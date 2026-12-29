
from launch import LaunchDescription
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch
from launch_ros.actions import Node, SetParameter


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder(
            "kuka_arm_mark1",
            package_name="kuka_arm_mark1_moveit_config"
        )
        .robot_description(
            mappings={"sim_mode": "true"}
        )
        .to_moveit_configs()
    )

    move_group = generate_move_group_launch(moveit_config)

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            str(moveit_config.package_path / "config" / "moveit.rviz")
        ],
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True}
        ]
    )

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=True),
        move_group,
        rviz
    ])

