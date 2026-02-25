from dataclasses import dataclass
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from typing import Any, Iterator


@dataclass
class ParameterConfig:
    descriptor: ParameterDescriptor
    default: Any


class GelloParameterConfig:
    """Configuration class for GELLO ROS2 parameters."""

    DEFAULT_COM_PORT = "/dev/ttyUSB0"
    DEFAULT_BAUDRATE = 57600
    DEFAULT_NUM_JOINTS = 7
    DEFAULT_JOINT_SIGNS = [1] * DEFAULT_NUM_JOINTS
    DEFAULT_BEST_OFFSETS = [0.0] * DEFAULT_NUM_JOINTS
    DEFAULT_GRIPPER_RANGE_RAD = (0.0, 0.0)
    DEFAULT_GRIPPER_INVERT = False
    DEFAULT_GRIPPER_CLOSE_BIAS = 0.0
    DEFAULT_GRIPPER_USE_INITIAL_OPEN_AS_REFERENCE = False
    DEFAULT_GRIPPER_AUTO_CLOSE_TRACKING = True
    DEFAULT_GRIPPER_CLOSE_TRACKING_EPSILON = 0.01
    DEFAULT_CONTROL_GAINS = [0] * DEFAULT_NUM_JOINTS
    DEFAULT_GOAL_POSITION = [0.0] * DEFAULT_NUM_JOINTS

    def __init__(self):
        self.hardware_params = [
            ParameterConfig(
                ParameterDescriptor(
                    name="com_port",
                    type=ParameterType.PARAMETER_STRING,
                    description="USB serial port path",
                    read_only=True,
                ),
                self.DEFAULT_COM_PORT,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gello_name",
                    type=ParameterType.PARAMETER_STRING,
                    description="GELLO device identifier",
                    read_only=True,
                ),
                self.DEFAULT_COM_PORT,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="dynamixel_baudrate",
                    type=ParameterType.PARAMETER_INTEGER,
                    description="Serial baudrate for Dynamixel communication",
                    read_only=True,
                ),
                self.DEFAULT_BAUDRATE,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="num_arm_joints",
                    type=ParameterType.PARAMETER_INTEGER,
                    description="Number of arm joints",
                    read_only=True,
                ),
                self.DEFAULT_NUM_JOINTS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="joint_signs",
                    type=ParameterType.PARAMETER_INTEGER_ARRAY,
                    description="Joint direction signs",
                    read_only=True,
                ),
                self.DEFAULT_JOINT_SIGNS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gripper",
                    type=ParameterType.PARAMETER_BOOL,
                    description="Enable gripper control",
                    read_only=True,
                ),
                True,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gripper_range_rad",
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    description="Gripper range in radians",
                    read_only=True,
                ),
                self.DEFAULT_GRIPPER_RANGE_RAD,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gripper_invert",
                    type=ParameterType.PARAMETER_BOOL,
                    description="Invert normalized gripper percentage",
                    read_only=True,
                ),
                self.DEFAULT_GRIPPER_INVERT,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gripper_close_bias",
                    type=ParameterType.PARAMETER_DOUBLE,
                    description="Bias percentage below which gripper command is forced to 0",
                    read_only=True,
                ),
                self.DEFAULT_GRIPPER_CLOSE_BIAS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gripper_use_initial_open_as_reference",
                    type=ParameterType.PARAMETER_BOOL,
                    description=(
                        "If true, use the startup trigger pose as open reference and apply "
                        "the configured gripper range span from there."
                    ),
                    read_only=True,
                ),
                self.DEFAULT_GRIPPER_USE_INITIAL_OPEN_AS_REFERENCE,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gripper_auto_close_tracking",
                    type=ParameterType.PARAMETER_BOOL,
                    description=(
                        "If true, update trigger close reference online when a new physical "
                        "minimum is observed."
                    ),
                    read_only=True,
                ),
                self.DEFAULT_GRIPPER_AUTO_CLOSE_TRACKING,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="gripper_close_tracking_epsilon",
                    type=ParameterType.PARAMETER_DOUBLE,
                    description=(
                        "Minimum additional close movement (rad) required before updating "
                        "the tracked trigger close reference."
                    ),
                    read_only=True,
                ),
                self.DEFAULT_GRIPPER_CLOSE_TRACKING_EPSILON,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="assembly_offsets",
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    description="Joint offset calibration",
                    read_only=True,
                ),
                self.DEFAULT_BEST_OFFSETS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="dynamixel_kp_p",
                    type=ParameterType.PARAMETER_INTEGER_ARRAY,
                    description="Proportional gains",
                    additional_constraints="0 to ~1000",
                    read_only=False,
                ),
                self.DEFAULT_CONTROL_GAINS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="dynamixel_kp_i",
                    type=ParameterType.PARAMETER_INTEGER_ARRAY,
                    description="Integral gains",
                    additional_constraints="0 to ~1000",
                    read_only=False,
                ),
                self.DEFAULT_CONTROL_GAINS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="dynamixel_kp_d",
                    type=ParameterType.PARAMETER_INTEGER_ARRAY,
                    description="Derivative gains",
                    additional_constraints="0 to ~1000",
                    read_only=False,
                ),
                self.DEFAULT_CONTROL_GAINS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="dynamixel_torque_enable",
                    type=ParameterType.PARAMETER_INTEGER_ARRAY,
                    description="GELLO Torque enabled",
                    additional_constraints="0 (disabled), 1 (enabled)",
                    read_only=False,
                ),
                [0] * self.DEFAULT_NUM_JOINTS,
            ),
            ParameterConfig(
                ParameterDescriptor(
                    name="dynamixel_goal_position",
                    type=ParameterType.PARAMETER_INTEGER_ARRAY,
                    description="Goal positions",
                    read_only=False,
                ),
                self.DEFAULT_GOAL_POSITION,
            ),
        ]

    def __iter__(self) -> Iterator[ParameterConfig]:
        """Return an iterator over the parameter configurations."""
        return iter(self.hardware_params)
