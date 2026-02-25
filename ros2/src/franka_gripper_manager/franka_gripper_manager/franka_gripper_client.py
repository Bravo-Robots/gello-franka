import rclpy
import time
from functools import partial
from rclpy.node import Node
from franka_msgs.action import Move
from franka_msgs.action import Grasp
from franka_msgs.action import Homing
from sensor_msgs.msg import JointState
from rclpy.action import ActionClient
from std_msgs.msg import Float32

DEFAULT_MOVE_ACTION_TOPIC = "franka_gripper/move"
DEFAULT_GRASP_ACTION_TOPIC = "franka_gripper/grasp"
DEFAULT_HOMING_ACTION_TOPIC = "franka_gripper/homing"
DEFAULT_JOINT_STATES_TOPIC = "franka_gripper/joint_states"
DEFAULT_GRIPPER_COMMAND_TOPIC = "gripper/gripper_client/target_gripper_width_percent"


class GripperClient(Node):
    def __init__(self):
        super().__init__("gripper_client")

        self.declare_parameter("move_action_topic", DEFAULT_MOVE_ACTION_TOPIC)
        self.declare_parameter("grasp_action_topic", DEFAULT_GRASP_ACTION_TOPIC)
        self.declare_parameter("homing_action_topic", DEFAULT_HOMING_ACTION_TOPIC)
        self.declare_parameter("gripper_command_topic", DEFAULT_GRIPPER_COMMAND_TOPIC)
        self.declare_parameter("joint_states_topic", DEFAULT_JOINT_STATES_TOPIC)
        self.declare_parameter("move_speed", 1.0)
        self.declare_parameter("close_threshold_percent", 0.5)
        self.declare_parameter("grasp_width", 0.0)
        self.declare_parameter("grasp_speed", 1.0)
        self.declare_parameter("grasp_force", 70.0)
        self.declare_parameter("grasp_epsilon_inner", 0.08)
        self.declare_parameter("grasp_epsilon_outer", 0.08)

        move_action_topic = (
            self.get_parameter("move_action_topic").get_parameter_value().string_value
        )
        grasp_action_topic = (
            self.get_parameter("grasp_action_topic").get_parameter_value().string_value
        )
        homing_action_topic = (
            self.get_parameter("homing_action_topic").get_parameter_value().string_value
        )
        gripper_command_topic = (
            self.get_parameter("gripper_command_topic").get_parameter_value().string_value
        )
        joint_states_topic = (
            self.get_parameter("joint_states_topic").get_parameter_value().string_value
        )
        self._move_speed = self.get_parameter("move_speed").get_parameter_value().double_value
        self._close_threshold_percent = (
            self.get_parameter("close_threshold_percent").get_parameter_value().double_value
        )
        self._grasp_width = self.get_parameter("grasp_width").get_parameter_value().double_value
        self._grasp_speed = self.get_parameter("grasp_speed").get_parameter_value().double_value
        self._grasp_force = self.get_parameter("grasp_force").get_parameter_value().double_value
        self._grasp_epsilon_inner = (
            self.get_parameter("grasp_epsilon_inner").get_parameter_value().double_value
        )
        self._grasp_epsilon_outer = (
            self.get_parameter("grasp_epsilon_outer").get_parameter_value().double_value
        )

        self._ACTION_SERVER_TIMEOUT = 10.0
        self._MIN_GRIPPER_WIDTH_PERCENT = 0.0
        self._MAX_GRIPPER_WIDTH_PERCENT = 1.0
        self._gripper_command_transmitted = True
        self._max_width = 0.0
        self._last_gripper_command = self._max_width * self._MAX_GRIPPER_WIDTH_PERCENT

        self.get_logger().info("Initializing gripper client...")
        self._home_gripper(homing_action_topic)
        self._get_max_gripper_width(joint_states_topic)

        self.get_logger().info("Subscribing to gripper commands...")
        self._gripper_command_subscription = self.create_subscription(
            Float32, gripper_command_topic, self._gripper_command_callback, 10
        )
        self._move_action_client = ActionClient(self, Move, move_action_topic)
        self._grasp_action_client = ActionClient(self, Grasp, grasp_action_topic)

        self.get_logger().info("Waiting for gripper move action server...")
        if not self._move_action_client.wait_for_server(timeout_sec=self._ACTION_SERVER_TIMEOUT):
            raise RuntimeError(
                f"Move action server not available after {self._ACTION_SERVER_TIMEOUT} seconds!"
            )
        self.get_logger().info("Waiting for gripper grasp action server...")
        if not self._grasp_action_client.wait_for_server(timeout_sec=self._ACTION_SERVER_TIMEOUT):
            raise RuntimeError(
                f"Grasp action server not available after {self._ACTION_SERVER_TIMEOUT} seconds!"
            )

        self.get_logger().info("Gripper client initialized!")

    def _home_gripper(self, homing_action_topic: str) -> None:
        self.get_logger().info("Starting gripper homing...")
        homing_client = ActionClient(self, Homing, homing_action_topic)

        self.get_logger().info(f"Waiting for homing action server {homing_action_topic}...")
        if not homing_client.wait_for_server(timeout_sec=self._ACTION_SERVER_TIMEOUT):
            raise RuntimeError(
                f"Homing action server not available after {self._ACTION_SERVER_TIMEOUT} seconds!"
            )

        self.get_logger().info("Homing action server found!")
        goal_msg = Homing.Goal()
        future = homing_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            raise RuntimeError("Homing action rejected!")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        time.sleep(2)

        if result.result.success:
            self.get_logger().info("Gripper homing successful!")
        else:
            raise RuntimeError("Gripper homing failed!")

    def _get_max_gripper_width(self, joint_states_topic: str) -> None:
        self.get_logger().info("Readout maximum gripper width...")
        future = rclpy.task.Future()

        def joint_state_callback(msg):
            _INDEX_FINGER_LEFT = 0
            self._max_width = 2 * msg.position[_INDEX_FINGER_LEFT]
            self.get_logger().info(f"Maximum gripper width determined: {self._max_width}")
            future.set_result(True)

        self.get_logger().info(f"Subscribing to {joint_states_topic}...")
        gripper_subscription = self.create_subscription(
            JointState, joint_states_topic, joint_state_callback, 10
        )

        self.get_logger().info(f"Waiting for {joint_states_topic}...")
        rclpy.spin_until_future_complete(self, future)

        self.get_logger().info(f"Unsubscribing from {joint_states_topic}")
        self.destroy_subscription(gripper_subscription)

    def _gripper_command_callback(self, msg: Float32) -> None:
        new_open_width_percent = max(
            self._MIN_GRIPPER_WIDTH_PERCENT, min(self._MAX_GRIPPER_WIDTH_PERCENT, msg.data)
        )
        new_open_width = self._max_width * new_open_width_percent
        if self._gripper_command_transmitted and new_open_width != self._last_gripper_command:
            self._send_gripper_command(new_open_width, new_open_width_percent)
            self._last_gripper_command = new_open_width
            self._gripper_command_transmitted = False

    def _send_gripper_command(self, gripper_position: float, gripper_position_percent: float) -> None:
        if gripper_position_percent <= self._close_threshold_percent:
            self._send_grasp_command()
            return

        self._send_move_command(gripper_position)

    def _send_move_command(self, gripper_position: float) -> None:
        goal_msg = Move.Goal()
        goal_msg.width = gripper_position
        goal_msg.speed = self._move_speed
        self._future = self._move_action_client.send_goal_async(goal_msg)
        self._future.add_done_callback(partial(self._gripper_response_callback, command_name="Move"))

    def _send_grasp_command(self) -> None:
        goal_msg = Grasp.Goal()
        goal_msg.width = max(0.0, min(self._max_width, self._grasp_width))
        goal_msg.speed = self._grasp_speed
        goal_msg.force = self._grasp_force
        goal_msg.epsilon.inner = self._grasp_epsilon_inner
        goal_msg.epsilon.outer = self._grasp_epsilon_outer
        self._future = self._grasp_action_client.send_goal_async(goal_msg)
        self._future.add_done_callback(partial(self._gripper_response_callback, command_name="Grasp"))

    def _gripper_response_callback(self, future: rclpy.task.Future, command_name: str) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # pragma: no cover - defensive path
            self.get_logger().error(f"{command_name} goal request failed: {exc}")
            self._gripper_command_transmitted = True
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warning(
                f"{command_name} goal rejected with status: "
                f"{getattr(goal_handle, 'status', 'unknown')}"
            )
            self._gripper_command_transmitted = True
            return

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(
            partial(self._get_result_callback, command_name=command_name)
        )

    def _get_result_callback(self, future: rclpy.task.Future, command_name: str) -> None:
        try:
            result = future.result().result
            self.get_logger().info(f"{command_name} result: {result}")
        except Exception as exc:  # pragma: no cover - defensive path
            self.get_logger().error(f"{command_name} result failed: {exc}")
        self._gripper_command_transmitted = True


def main(args=None):
    rclpy.init(args=args)
    gripper_client = GripperClient()
    rclpy.spin(gripper_client)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
