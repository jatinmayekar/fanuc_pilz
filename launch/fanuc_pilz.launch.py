# fanuc_pilz.launch.py
#
# Launches everything needed to run the fanuc_pilz demo:
#   1. Hardware interface (real or mock)
#   2. MoveIt move_group (with both OMPL and Pilz planners loaded)
#   3. RViz for visualisation
#   4. The fanuc_pilz_node that does the back-and-forth motion
#
# Usage:
#   Mock mode (no real robot):
#     ros2 launch fanuc_pilz fanuc_pilz.launch.py robot_model:=crx5ia use_mock:=true
#
#   Real robot:
#     ros2 launch fanuc_pilz fanuc_pilz.launch.py robot_model:=crx5ia use_mock:=false robot_ip:=192.168.1.100

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
import os


def launch_setup(context, *args, **kwargs):
    robot_model = LaunchConfiguration("robot_model")
    robot_ip = LaunchConfiguration("robot_ip")
    ros2_control_config = LaunchConfiguration("ros2_control_config")
    gpio_configuration = LaunchConfiguration("gpio_configuration")
    use_mock = LaunchConfiguration("use_mock")

    nodes_to_launch = []

    # ------------------------------------------------------------------
    # 1. Hardware interface – pick real or mock based on use_mock arg
    # ------------------------------------------------------------------
    include_fanuc_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("fanuc_hardware_interface"),
                "launch",
                "fanuc_physical_control.launch.py",
            ]),
        ),
        launch_arguments={
            "robot_model": robot_model,
            "robot_series": "crx",
            "robot_ip": robot_ip,
            "gpio_configuration": gpio_configuration,
            "ros2_control_config": ros2_control_config,
            "launch_rviz": "false",
            "use_mock": use_mock,
        }.items(),
        condition=UnlessCondition(use_mock),
    )
    nodes_to_launch.append(include_fanuc_control)

    include_fanuc_mock_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("fanuc_hardware_interface"),
                "launch",
                "fanuc_mock_control.launch.py",
            ]),
        ),
        launch_arguments={
            "robot_model": robot_model,
            "robot_series": "crx",
            "gpio_configuration": gpio_configuration,
            "ros2_control_config": ros2_control_config,
            "launch_rviz": "false",
        }.items(),
        condition=IfCondition(use_mock),
    )
    nodes_to_launch.append(include_fanuc_mock_control)

    # ------------------------------------------------------------------
    # 2. MoveIt configuration (robot description, SRDF, planners, etc.)
    # ------------------------------------------------------------------
    description_arguments = {
        "robot_ip": robot_ip.perform(context),
        "use_mock": use_mock.perform(context),
        "gpio_configuration": gpio_configuration.perform(context),
    }

    urdf_full_path = os.path.join(
        get_package_share_directory("fanuc_hardware_interface"),
        "robot",
        f"{robot_model.perform(context)}.urdf.xacro",
    )

    moveit_config = (
        MoveItConfigsBuilder(
            robot_model.perform(context), package_name="fanuc_moveit_config"
        )
        .robot_description(
            file_path=urdf_full_path, mappings=description_arguments
        )
        .robot_description_semantic(
            file_path=f"srdf/{robot_model.perform(context)}.srdf"
        )
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        # Load BOTH planners so move_group knows about Pilz AND OMPL
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner"]
        )
        .to_moveit_configs()
    )

    # ------------------------------------------------------------------
    # 3. move_group node – MoveIt's central action server
    # ------------------------------------------------------------------
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="log",
        parameters=[moveit_config.to_dict()],
    )
    nodes_to_launch.append(move_group_node)

    # ------------------------------------------------------------------
    # 4. RViz – visualisation
    # ------------------------------------------------------------------
    rviz_file = PathJoinSubstitution(
        [FindPackageShare("fanuc_moveit_config"), "rviz", "view_robot.rviz"]
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="both",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        arguments=["--display-config", rviz_file],
    )
    nodes_to_launch.append(rviz_node)

    # ------------------------------------------------------------------
    # 5. fanuc_pilz_node – back-and-forth motion demo
    # ------------------------------------------------------------------
    fanuc_pilz_node = Node(
        package="fanuc_pilz",
        executable="fanuc_pilz_node",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )
    nodes_to_launch.append(fanuc_pilz_node)

    return nodes_to_launch


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "robot_model",
            description="The robot model (required).",
            choices=["crx5ia", "crx10ia", "crx10ia_l", "crx20ia_l", "crx30ia"],
        ),
        DeclareLaunchArgument(
            "robot_ip",
            default_value="192.168.1.100",
            description="The robot's IP address.",
        ),
        DeclareLaunchArgument(
            "ros2_control_config",
            default_value=PathJoinSubstitution([
                FindPackageShare("fanuc_hardware_interface"),
                "config",
                "ros2_controllers.yaml",
            ]),
            description="ROS 2 control configuration file for the controllers.",
        ),
        DeclareLaunchArgument(
            "gpio_configuration",
            default_value=PathJoinSubstitution([
                FindPackageShare("fanuc_hardware_interface"),
                "config",
                "example_gpio_config.yaml",
            ]),
            description="YAML file to specify the GPIO configuration.",
        ),
        DeclareLaunchArgument(
            "use_mock",
            default_value="false",
            description="Whether to use a mock hardware interface.",
        ),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
