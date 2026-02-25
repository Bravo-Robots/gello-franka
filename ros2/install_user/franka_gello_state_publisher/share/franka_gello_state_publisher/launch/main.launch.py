import os
import glob
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def load_yaml(file_path):
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"File not found: {file_path}")
    with open(file_path, "r") as file:
        return yaml.safe_load(file)


def resolve_com_port(configured_port: str) -> str:
    if configured_port.startswith("/"):
        return configured_port

    by_id_port = os.path.join("/dev/serial/by-id", configured_port)
    if os.path.exists(by_id_port):
        return by_id_port

    direct_port = os.path.join("/dev", configured_port)
    if os.path.exists(direct_port):
        return direct_port

    serial_candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if len(serial_candidates) == 1:
        return serial_candidates[0]

    return by_id_port


def generate_robot_nodes(context):
    config_file_name = LaunchConfiguration("config_file").perform(context)
    package_config_dir = FindPackageShare("franka_gello_state_publisher").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)
    configs = load_yaml(config_file)
    nodes = []
    for item_name, config in configs.items():
        namespace = config["namespace"]
        com_port = resolve_com_port(config["com_port"])
        nodes.append(
            Node(
                package="franka_gello_state_publisher",
                executable="gello_publisher",
                name="gello_publisher",
                namespace=namespace,
                output="screen",
                on_exit=Shutdown(),
                parameters=[
                    {"com_port": com_port},
                    {"gello_name": item_name},
                    {"dynamixel_baudrate": config.get("dynamixel_baudrate", 57600)},
                    {"num_arm_joints": config["num_arm_joints"]},
                    {"joint_signs": config["joint_signs"]},
                    {"gripper": config["gripper"]},
                    {"gripper_range_rad": config["gripper_range_rad"]},
                    {"gripper_invert": config.get("gripper_invert", False)},
                    {"gripper_close_bias": config.get("gripper_close_bias", 0.0)},
                    {
                        "gripper_use_initial_open_as_reference": config.get(
                            "gripper_use_initial_open_as_reference", False
                        )
                    },
                    {
                        "gripper_auto_close_tracking": config.get(
                            "gripper_auto_close_tracking", True
                        )
                    },
                    {
                        "gripper_close_tracking_epsilon": config.get(
                            "gripper_close_tracking_epsilon", 0.01
                        )
                    },
                    {"assembly_offsets": config["assembly_offsets"]},
                    {"dynamixel_kp_p": config["dynamixel_kp_p"]},
                    {"dynamixel_kp_i": config["dynamixel_kp_i"]},
                    {"dynamixel_kp_d": config["dynamixel_kp_d"]},
                    {"dynamixel_goal_position": config["dynamixel_goal_position"]},
                    {"dynamixel_torque_enable": config["dynamixel_torque_enable"]},
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="example_single.yaml",
                description="Name of the gello configuration file to load",
            ),
            OpaqueFunction(function=generate_robot_nodes),
        ]
    )
