from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config_pkg = "ir_movit_config"
    moveit_config = MoveItConfigsBuilder("ir_gripper", package_name=moveit_config_pkg).to_moveit_configs()

    apriltag_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('group33_apriltag_ros'),
                'launch',
                'camera_36h11.launch.py'
            ])
        )
    )

    ir_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ir_launch'),
                'launch',
                'assignment_2.launch.py'
            ])
        )
    )

    robot = Node(
        package='group33_assignment_2',
        executable='robot',
        name='robot',
        parameters=[
            {"use_sim_time": True},
            moveit_config.to_dict(),
        ],
        output="screen"
    )

    camera = Node(
        package='group33_assignment_2',
        executable='camera',
        name='camera'
    )

    return LaunchDescription([
        ir_launch,
        apriltag_launch,
        robot,
        camera
    ])


