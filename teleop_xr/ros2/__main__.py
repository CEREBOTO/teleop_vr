from __future__ import annotations

import os
import threading
import json
import time
import sys
import asyncio
import types
from typing import Any, Optional, TYPE_CHECKING
from dataclasses import asdict
import cv2
import numpy as np
import tyro
from loguru import logger
from teleop_xr import Teleop
from teleop_xr.video_stream import ExternalVideoSource
from teleop_xr.config import TeleopSettings
from teleop_xr.ros2.cli import Ros2CLI
from teleop_xr.messages import XRState
from teleop_xr.events import EventProcessor, EventSettings, ButtonEvent
from teleop_xr.ik_utils import (
    ensure_ik_dependencies,
    list_available_robots as _default_list_available_robots,
)
from teleop_xr.utils.joint_limiter import SmoothJointLimiter
from teleop_xr.utils.config import get_config
import transforms3d as t3d

if TYPE_CHECKING:
    from teleop_xr.ik.robot import BaseRobot
    from teleop_xr.ik.controller import IKController


def list_available_robots() -> dict[str, str]:
    """Return the robots entry points exposed by the IK module."""
    return _default_list_available_robots()


def list_robots_or_exit() -> None:
    try:
        robots = list_available_robots()
        logger.info("Available robots (via entry points):")
        if not robots:
            logger.info("  None")
        for name, path in robots.items():
            logger.info(f"  {name}: {path}")
    except ImportError:
        logger.error(
            "IK dependencies not installed. Install with: pip install 'teleop-xr[ik]'"
        )
        sys.exit(1)
    return


def load_robot_class(robot_spec: str | None = None) -> type[BaseRobot]:
    from teleop_xr.ik.loader import load_robot_class as _load_robot_class

    return _load_robot_class(robot_spec)


ROS_AVAILABLE = False
ROS_IMPORT_ERROR: ImportError | None = None
ALLOW_MISSING_ROS = os.environ.get("TELEOP_XR_ALLOW_NO_ROS") == "1"

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Pose, PoseStamped, PoseArray, TransformStamped
    from sensor_msgs.msg import Joy, Image, CompressedImage, JointState
    from trajectory_msgs.msg import (  # type: ignore[no-redef]
        JointTrajectory,  # noqa: F811
        JointTrajectoryPoint,  # noqa: F811
    )
    from std_msgs.msg import Float64, Float64MultiArray, String
    from tf2_ros import TransformBroadcaster
    from builtin_interfaces.msg import Time

    try:
        from cv_bridge import CvBridge

        HAS_CV_BRIDGE = True
    except Exception:
        HAS_CV_BRIDGE = False
except ImportError as exc:
    ROS_AVAILABLE = False
    ROS_IMPORT_ERROR = ImportError(
        "ROS2 is not sourced. Please source ROS2 before running this script."
    )
    ROS_IMPORT_ERROR.__cause__ = exc
    rclpy = types.ModuleType("rclpy")

    def _noop(*args, **kwargs):
        pass

    setattr(rclpy, "init", _noop)
    setattr(rclpy, "shutdown", _noop)
    setattr(rclpy, "spin", _noop)
    setattr(rclpy, "spin_once", _noop)
    setattr(rclpy, "ok", lambda: False)
    qos_ns = types.SimpleNamespace(
        QoSProfile=lambda *args, **kwargs: None,
        DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=0),
    )
    setattr(rclpy, "qos", qos_ns)
    node_module = types.ModuleType("rclpy.node")
    setattr(
        node_module,
        "Node",
        type(
            "FakeNode",
            (),
            {
                "get_logger": lambda self: types.SimpleNamespace(
                    info=_noop, error=_noop, warn=_noop
                )
            },
        ),
    )
    setattr(rclpy, "node", node_module)
    sys.modules["rclpy"] = rclpy
    sys.modules["rclpy.node"] = node_module
    Node = Pose = PoseStamped = PoseArray = TransformStamped = Joy = Image = (
        CompressedImage
    ) = JointState = type("_Dummy", (), {"__init__": lambda self, **kwargs: None})
    JointTrajectory = JointTrajectoryPoint = type(
        "_DummyTraj", (), {"__init__": lambda self, **kwargs: None}
    )
    Float64 = String = type(
        "_DummyField", (), {"__init__": lambda self, **kwargs: None}
    )
    TransformBroadcaster = type(
        "_DummyBroadcaster", (), {"__init__": lambda self, **kwargs: None}
    )
    Time = Duration = type(
        "_DummyTime",
        (),
        {
            "__init__": lambda self, **kwargs: (
                setattr(self, "sec", kwargs.get("sec", 0))
                or setattr(self, "nanosec", kwargs.get("nanosec", 0))
            )
        },
    )
    HAS_CV_BRIDGE = False
    CvBridge = None
else:
    ROS_AVAILABLE = True
    ROS_IMPORT_ERROR = None


def ensure_ros_available() -> None:
    if ROS_AVAILABLE or ALLOW_MISSING_ROS:
        return
    raise ROS_IMPORT_ERROR or ImportError(
        "ROS2 is not sourced. Please source ROS2 before running this script."
    )


class RosBridgeHandler:
    """
    Redirects Loguru messages to the ROS 2 logging system.
    """

    def __init__(self, node: Node):
        self.ros_logger = node.get_logger()

    def write(self, message):
        # Extract the log record information
        record = message.record
        level = record["level"].name
        msg = record["message"]

        # Map Loguru levels to ROS 2 logging methods
        if level == "DEBUG":
            self.ros_logger.debug(msg)
        elif level == "INFO":
            self.ros_logger.info(msg)
        elif level == "WARNING":
            self.ros_logger.warn(msg)
        elif level == "ERROR":
            self.ros_logger.error(msg)
        elif level == "CRITICAL":
            self.ros_logger.fatal(msg)


XR_HAND_JOINTS = [
    "wrist",
    "thumb-metacarpal",
    "thumb-phalanx-proximal",
    "thumb-phalanx-distal",
    "thumb-tip",
    "index-finger-metacarpal",
    "index-finger-phalanx-proximal",
    "index-finger-phalanx-intermediate",
    "index-finger-phalanx-distal",
    "index-finger-tip",
    "middle-finger-metacarpal",
    "middle-finger-phalanx-proximal",
    "middle-finger-phalanx-intermediate",
    "middle-finger-phalanx-distal",
    "middle-finger-tip",
    "ring-finger-metacarpal",
    "ring-finger-phalanx-proximal",
    "ring-finger-phalanx-intermediate",
    "ring-finger-phalanx-distal",
    "ring-finger-tip",
    "pinky-finger-metacarpal",
    "pinky-finger-phalanx-proximal",
    "pinky-finger-phalanx-intermediate",
    "pinky-finger-phalanx-distal",
    "pinky-finger-tip",
]


def pose_dict_to_matrix(pose):
    if not pose or "position" not in pose or "orientation" not in pose:
        return None
    pos = pose["position"]
    quat = pose["orientation"]
    return t3d.affines.compose(
        [pos["x"], pos["y"], pos["z"]],
        t3d.quaternions.quat2mat([quat["w"], quat["x"], quat["y"], quat["z"]]),
        [1.0, 1.0, 1.0],
    )


def matrix_to_pose_msg(mat):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (
        float(mat[0, 3]),
        float(mat[1, 3]),
        float(mat[2, 3]),
    )
    quat = t3d.quaternions.mat2quat(mat[:3, :3])
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = (
        float(quat[0]),
        float(quat[1]),
        float(quat[2]),
        float(quat[3]),
    )
    return pose


def pose_msg_to_dict(pose: Any) -> dict[str, dict[str, float]]:
    return {
        "position": {
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            "z": float(pose.position.z),
        },
        "orientation": {
            "w": float(pose.orientation.w),
            "x": float(pose.orientation.x),
            "y": float(pose.orientation.y),
            "z": float(pose.orientation.z),
        },
    }


def supported_absolute_frames(robot: "BaseRobot") -> list[str]:
    return [frame for frame in ("left", "right") if frame in robot.supported_frames]


def pose_array_to_absolute_targets(
    robot: "BaseRobot", msg: Any
) -> dict[str, dict[str, dict[str, float]]]:
    frames = supported_absolute_frames(robot)
    if not frames:
        raise ValueError("Robot does not support left or right end-effectors")
    if not msg.poses:
        raise ValueError("PoseArray command is empty")
    if len(frames) > 1 and len(msg.poses) < len(frames):
        raise ValueError(
            f"Expected {len(frames)} poses for frames {frames}, received {len(msg.poses)}"
        )

    targets: dict[str, dict[str, dict[str, float]]] = {}
    for frame, pose in zip(frames, msg.poses):
        targets[frame] = pose_msg_to_dict(pose)
    return targets


def ms_to_time(ms):
    sec = int(ms / 1000)
    nanosec = int((ms % 1000) * 1e6)
    return Time(sec=sec, nanosec=nanosec)


def get_urdf_from_topic(node, topic, timeout):
    ensure_ros_available()
    node.get_logger().info(f"Fetching URDF from topic {topic} (timeout={timeout}s)...")
    urdf_str = None
    event = threading.Event()

    def callback(msg: String):
        nonlocal urdf_str
        urdf_str = msg.data
        event.set()

    sub = node.create_subscription(
        String,
        topic,
        callback,
        rclpy.qos.QoSProfile(
            depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        ),
    )

    # Wait for message
    start_time = time.time()
    while rclpy.ok() and not event.is_set() and (time.time() - start_time) < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_subscription(sub)

    if urdf_str:
        node.get_logger().info(f"Successfully fetched URDF ({len(urdf_str)} bytes)")
    else:
        node.get_logger().warning("Failed to fetch URDF from topic")

    return urdf_str


class ROSImageToVideoSource:
    def __init__(self, node, topic, source: ExternalVideoSource):
        self.node = node
        self.source = source
        self.bridge = CvBridge() if HAS_CV_BRIDGE else None

        if topic.endswith("/compressed"):
            self.sub = node.create_subscription(
                CompressedImage, topic, self.callback, 10
            )
        else:
            self.sub = node.create_subscription(Image, topic, self.callback, 10)

    def callback(self, msg):
        if isinstance(msg, CompressedImage):
            if not HAS_CV_BRIDGE:
                self.node.get_logger().error(
                    "cv_bridge not available, cannot decode CompressedImage"
                )
                return
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        elif isinstance(msg, Image):
            if HAS_CV_BRIDGE:
                frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            else:
                dtype = np.uint8
                if msg.encoding == "rgb8":
                    frame_rgb = np.frombuffer(msg.data, dtype=dtype).reshape(
                        msg.height, msg.width, 3
                    )
                    frame = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
                elif msg.encoding == "bgr8":
                    frame = np.frombuffer(msg.data, dtype=dtype).reshape(
                        msg.height, msg.width, 3
                    )
                elif msg.encoding == "mono8":
                    frame = np.frombuffer(msg.data, dtype=dtype).reshape(
                        msg.height, msg.width, 1
                    )
                    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                else:
                    self.node.get_logger().warning(
                        f"Unsupported image encoding: {msg.encoding}"
                    )
                    return
        else:
            self.node.get_logger().error(f"Unknown message type: {type(msg)}")
            return

        self.source.put_frame(frame)


def build_joy(gamepad):
    if not gamepad:
        return None, None
    buttons_list = gamepad.get("buttons", [])
    buttons = [1 if b.get("pressed") else 0 for b in buttons_list]
    axes = [float(val) for val in gamepad.get("axes", [])] + [
        float(b.get("value", 0.0)) for b in buttons_list
    ]
    touched = [1 if b.get("touched") else 0 for b in buttons_list]
    return (buttons, axes), touched


_GRIPPER_JOINT_KEYWORDS = ("finger", "gripper")


def _is_gripper_joint(name: str) -> bool:
    return any(kw in name.lower() for kw in _GRIPPER_JOINT_KEYWORDS)


def build_publish_groups(
    node: Any,
    robot: "BaseRobot",
    cli: "Ros2CLI",
) -> list[tuple[Any, list[str], list[int]]]:
    """Build forward-command publish groups from CLI configuration.

    In split mode (left/right output topics set), arm joints are partitioned
    into left/right groups and gripper joints are excluded (handled separately).
    In single-topic mode, all actuated joints are published together.

    Always uses Float64MultiArray (forward_command_controller position interface).
    Returns list of (publisher, joint_names, joint_indices) tuples.
    """
    actuated = robot.actuated_joint_names

    if cli.left_output_topic and cli.right_output_topic:
        left_names: list[str] = []
        left_indices: list[int] = []
        right_names: list[str] = []
        right_indices: list[int] = []

        for i, name in enumerate(actuated):
            if _is_gripper_joint(name):
                continue
            lower = name.lower()
            if "left" in lower:
                left_names.append(name)
                left_indices.append(i)
            elif "right" in lower:
                right_names.append(name)
                right_indices.append(i)

        groups: list[tuple[Any, list[str], list[int]]] = []
        if left_names:
            left_pub = node.create_publisher(
                Float64MultiArray, cli.left_output_topic, 1
            )
            groups.append((left_pub, left_names, left_indices))
        if right_names:
            right_pub = node.create_publisher(
                Float64MultiArray, cli.right_output_topic, 1
            )
            groups.append((right_pub, right_names, right_indices))

        if groups:
            node.get_logger().info(
                f"Bimanual split mode (forward_position): "
                f"left={len(left_names)} joints -> {cli.left_output_topic}, "
                f"right={len(right_names)} joints -> {cli.right_output_topic}"
            )
            return groups

    pub = node.create_publisher(Float64MultiArray, cli.output_topic, 1)
    return [(pub, list(actuated), list(range(len(actuated))))]


class GripperBridge:
    """Bridges VR trigger values to ROS2 GripperCommand actions."""

    def __init__(
        self,
        node: Any,
        left_topic: Optional[str],
        right_topic: Optional[str],
        max_position: float = 0.04,
    ):
        self.node = node
        self.max_position = max_position
        self._last_left = -1.0
        self._last_right = -1.0
        self._threshold = 0.05
        self._left_client: Any = None
        self._right_client: Any = None
        self._action_type: Any = None

        if not ROS_AVAILABLE:
            return
        if not left_topic and not right_topic:
            return

        try:
            from control_msgs.action import GripperCommand as GripperCommandAction
            from rclpy.action import ActionClient

            self._action_type = GripperCommandAction
            if left_topic:
                self._left_client = ActionClient(
                    node, GripperCommandAction, left_topic
                )
                node.get_logger().info(f"Gripper action client: {left_topic}")
            if right_topic:
                self._right_client = ActionClient(
                    node, GripperCommandAction, right_topic
                )
                node.get_logger().info(f"Gripper action client: {right_topic}")
        except ImportError:
            node.get_logger().warning(
                "control_msgs not installed, gripper control disabled. "
                "Install with: sudo apt install ros-${ROS_DISTRO}-control-msgs"
            )

    def open_grippers(self, timeout_sec: float = 5.0) -> None:
        """Send open command to both grippers on startup.

        This ensures grippers start in a known open state rather than
        whatever state they were left in previously.

        Args:
            timeout_sec: Maximum time to wait for action servers.
        """
        import time as time_module

        # Wait for action servers to be ready
        deadline = time_module.monotonic() + timeout_sec

        if self._left_client:
            while not self._left_client.server_is_ready():
                if time_module.monotonic() > deadline:
                    self.node.get_logger().warning(
                        "Left gripper action server not ready, skipping open"
                    )
                    break
                time_module.sleep(0.1)
            else:
                self._send_goal(self._left_client, 0.0)  # trigger=0 -> open
                self._last_left = 0.0
                self.node.get_logger().info("Left gripper opened on startup")

        if self._right_client:
            while not self._right_client.server_is_ready():
                if time_module.monotonic() > deadline:
                    self.node.get_logger().warning(
                        "Right gripper action server not ready, skipping open"
                    )
                    break
                time_module.sleep(0.1)
            else:
                self._send_goal(self._right_client, 0.0)  # trigger=0 -> open
                self._last_right = 0.0
                self.node.get_logger().info("Right gripper opened on startup")

    def update(self, left_trigger: float, right_trigger: float) -> None:
        """Send gripper goals when trigger value changes beyond threshold."""
        if self._left_client and abs(left_trigger - self._last_left) > self._threshold:
            self._send_goal(self._left_client, left_trigger)
            self._last_left = left_trigger
        if (
            self._right_client
            and abs(right_trigger - self._last_right) > self._threshold
        ):
            self._send_goal(self._right_client, right_trigger)
            self._last_right = right_trigger

    def _send_goal(self, client: Any, trigger_value: float) -> None:
        if not client.server_is_ready():
            return
        goal = self._action_type.Goal()
        goal.command.position = self.max_position * (1.0 - trigger_value)
        goal.command.max_effort = 10.0
        client.send_goal_async(goal)


class TeleopNode(Node):
    def __init__(self, cli: Ros2CLI):
        super().__init__("teleop")
        self.cli = cli


class IKWorker(threading.Thread):
    """
    Dedicated worker thread for IK calculations.
    Consumes the latest available XRState and processes it.
    Publishes Float64MultiArray position commands to ROS2 via ForwardCommandController.
    """

    def __init__(
        self,
        controller: IKController,
        robot: BaseRobot,
        publish_groups: list[tuple[Any, list[str], list[int]]],
        state_container: dict,
        node: "rclpy.node.Node",
        config: Any,
        teleop: Optional[Teleop] = None,
        q_lock: Optional[threading.Lock] = None,
    ):
        super().__init__(daemon=True)
        self.controller = controller
        self.robot = robot
        self.publish_groups = publish_groups
        self.state_container = state_container
        self.node = node
        self.config = config
        # Shutdown gate shared with main thread
        self._shutdown_event: threading.Event = state_container.get("shutdown_event", threading.Event())
        self.teleop = teleop
        self.q_lock = q_lock or threading.Lock()
        self.state_lock = threading.Lock()  # 专门保护 state_container
        self.teleop_loop = None
        self.latest_xr_state: Optional[XRState] = None
        self._traj_pub_count: int = 0
        self._last_traj_count: int = 0
        self._nan_count: int = 0
        self._last_log_time: float = 0.0
        self._last_axes_log_time: float = 0.0
        self._commanded_q: Optional[np.ndarray] = None
        self._last_ik_output: Optional[np.ndarray] = None

        # Rate limiter: ~50 Hz servo (tunable via env vars)
        self._last_publish_time: float = 0.0
        self._min_publish_interval: float = float(
            os.environ.get("TELEOP_MIN_PUBLISH_INTERVAL", "0.02")
        )
        self._last_ik_time: float = 0.0
        self._min_ik_interval: float = float(
            os.environ.get("TELEOP_MIN_IK_INTERVAL", "0.02")
        )

        # Realtime telemetry counters
        self._skipped_frames: int = 0
        self._ik_skips: int = 0
        self._loop_overruns: int = 0

        # Joint step limiting parameters (inspired by openarmx_teleop_vr_pico)
        # These provide smooth motion and prevent jerky movements
        self._joint_limiter = SmoothJointLimiter(
            slow_max_step_deg=self.config.slow_max_step_deg,
            fast_max_step_deg=self.config.fast_max_step_deg,
            control_rate=self.config.control_rate,
            softness=self.config.limiter_softness,
        )

        # Speed mode: False = slow/precision, True = fast
        self._is_full_speed = False

        # Legacy parameters (kept for backward compatibility)
        self._max_joint_delta: float = self.config.max_joint_delta
        self._min_joint_delta: float = self.config.min_joint_delta
        self._max_drift: float = self.config.max_drift

        # Enable smooth limiter by default
        self._use_smooth_limiter = self.config.use_smooth_limiter

        self.new_state_event = threading.Event()
        self.running = True

        self.node.get_logger().info(
            f"IKWorker initialized: slow_step={self.config.slow_max_step_deg}°, "
            f"fast_step={self.config.fast_max_step_deg}°, rate={self.config.control_rate}Hz, "
            f"smooth_limiter={self._use_smooth_limiter}"
        )

    def _safe_log_info(self, msg: str) -> None:
        if self._shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            self.node.get_logger().info(msg)
        except Exception:
            pass

    def _safe_log_warn(self, msg: str) -> None:
        if self._shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            self.node.get_logger().warning(msg)
        except Exception:
            pass

    def _safe_log_error(self, msg: str) -> None:
        if self._shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            self.node.get_logger().error(msg)
        except Exception:
            pass

    def set_teleop_loop(self, loop):
        self.teleop_loop = loop

    def set_speed_mode(self, is_full_speed: bool) -> None:
        """Set the speed mode for joint limiting.

        Args:
            is_full_speed: True for fast mode, False for slow/precision mode.
        """
        self._is_full_speed = is_full_speed
        self._joint_limiter.set_speed_mode(is_full_speed)

    def _detect_speed_mode_from_state(self, state: XRState) -> bool:
        """Detect speed mode from XR controller input.

        Uses right controller thumbstick Y-axis to control speed mode.
        Pushing the stick decisively enables fast mode.
        Note: different WebXR devices map the right thumbstick Y axis to
        different indices. We treat "up" as the fast-mode trigger.

        Args:
            state: The current XR state.

        Returns:
            True if fast mode should be enabled.
        """
        if state is None:
            return self._is_full_speed

        for device in state.devices:
            if device.role and hasattr(device.role, 'value'):
                is_controller = device.role.value == "controller"
            else:
                is_controller = str(device.role) == "controller"

            if is_controller and device.gamepad:
                # Check handedness
                is_right = False
                if device.handedness:
                    if hasattr(device.handedness, 'value'):
                        is_right = device.handedness.value == "right"
                    else:
                        is_right = str(device.handedness) == "right"

                if is_right and len(device.gamepad.axes) > 1:
                    # Debug (rate-limited): log right controller axes to verify
                    # WebXR mapping/sign conventions on different headsets (e.g., Quest).
                    try:
                        now = time.time()
                        if (now - self._last_axes_log_time) > 0.5:
                            axes = [float(a) for a in device.gamepad.axes]
                            buttons = []
                            try:
                                for b in (device.gamepad.buttons or [])[:8]:
                                    buttons.append(
                                        {
                                            "p": bool(getattr(b, "pressed", False) or b.get("pressed", False)),
                                            "t": bool(getattr(b, "touched", False) or b.get("touched", False)),
                                            "v": float(getattr(b, "value", 0.0) or b.get("value", 0.0)),
                                        }
                                    )
                            except Exception:
                                buttons = ["<unavailable>"]
                            self.node.get_logger().info(
                                f"[xr] right gamepad axes={axes} buttons0-7={buttons}"
                            )
                            self._last_axes_log_time = now
                    except Exception:
                        # Never let debug logging break control
                        pass

                    # Right thumbstick Y-axis (index 1) controls speed
                    axes = [float(a) for a in device.gamepad.axes]
                    # Preferred (Quest/WebXR common): right thumbstick Y at index 3.
                    # On Quest, pushing UP yields a negative value (≈ -1.0).
                    if len(axes) > 3:
                        return axes[3] < -0.5

                    # Fallback (older mapping used by some devices): right thumbstick Y at index 1.
                    if len(axes) > 1:
                        return axes[1] > 0.5

                    # Fallback: thumbstick press can be used to engage fast mode
                    # (useful if axes are not reported by the headset/browser)
                    try:
                        buttons = device.gamepad.buttons or []
                        if len(buttons) > 3:
                            b3 = buttons[3]
                            pressed = bool(
                                getattr(b3, "pressed", False) or (b3.get("pressed", False) if isinstance(b3, dict) else False)
                            )
                            if pressed:
                                return True
                    except Exception:
                        pass

                    return False

        return self._is_full_speed

    def update_state(self, state: XRState):
        """Thread-safe update of the latest state."""
        with self.state_lock:
            self.latest_xr_state = state
        self.new_state_event.set()

    def update_absolute_targets(
        self, targets: dict[str, dict[str, dict[str, float]]]
    ) -> None:
        with self.state_lock:
            self.state_container["ee_absolute_targets"] = targets
        self.new_state_event.set()

    def _send_config_to_controllers(
        self,
        config: np.ndarray,
    ) -> None:
        """Publish direct joint position commands via ForwardCommandController.
        
        Each call sends the latest IK solution as a Float64MultiArray
        on the per-arm command topic. No trajectory interpolation,
        no duration, no spline — pure realtime joint servo.
        """
        if not self.running:
            return
        if self._shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        for pub, names, indices in self.publish_groups:
            try:
                msg = Float64MultiArray()
                msg.data = [float(config[i]) for i in indices]
                pub.publish(msg)
            except Exception:
                pass  # node already destroyed during shutdown

    def run(self):
        from teleop_xr.ik.control_mode import ControlMode

        # Wait for joint_state_callback to populate actual joint positions
        # from the hardware (or mock) before commanding any motion.
        self.node.get_logger().info(
            "Waiting for joint state feedback before moving to initial position..."
        )
        deadline = time.monotonic() + 5.0
        got_state = False
        while time.monotonic() < deadline:
            with self.q_lock:
                q = self.state_container["q"]
            if q is not None and np.any(q != 0.0):
                got_state = True
                break
            time.sleep(0.1)

        if not got_state:
            self.node.get_logger().warning(
                "No non-zero joint state received within 5 s, assuming zero start"
            )

        default_config = np.array(self.robot.get_default_config())
        with self.q_lock:
            current_q = self.state_container["q"].copy()
        max_travel = float(np.max(np.abs(default_config - current_q)))

        # Scale duration to the largest joint displacement (min 2 s, max 4 s)
        move_duration_s = float(np.clip(max_travel / 0.35, 2.0, 4.0))

        self.node.get_logger().info(
            f"Moving to initial position (max_travel={max_travel:.3f} rad, "
            f"duration={move_duration_s:.2f} s)"
        )

        # Joint-space interpolation: current → ready pose, ~30 Hz steps.
        # Avoids the "instant jerk" of a single-step command while keeping
        # the realtime teleop loop (IK/engage/velocity-clamp) untouched.
        step_count = int(move_duration_s * 30)  # ~30 Hz
        if step_count < 2:
            step_count = 2
        dt = move_duration_s / step_count
        start_q = current_q.copy()
        for i in range(step_count + 1):
            if not self.running:
                break
            alpha = i / step_count
            q = (1.0 - alpha) * start_q + alpha * default_config
            self._send_config_to_controllers(q)
            if i < step_count:
                time.sleep(dt)
        with self.q_lock:
            self.state_container["q"] = default_config.copy()

        while self.running:
            if not self.new_state_event.wait(timeout=0.1):
                continue

            self.new_state_event.clear()

            state = self.latest_xr_state
            if (
                state is None
                and self.state_container.get("ee_absolute_targets") is None
            ):
                continue

            try:
                t0_start = time.perf_counter()
                was_active = self.controller.active
                deadman_active = bool(self.state_container.get("deadman_active", False))

                with self.q_lock:
                    state_q = self.state_container["q"].copy()
                    hw_q_for_seed = self.state_container.get("hw_q")
                    if hw_q_for_seed is not None:
                        hw_q_for_seed = hw_q_for_seed.copy()

                if deadman_active and self._commanded_q is not None:
                    current_config = self._commanded_q.copy()
                else:
                    current_config = state_q
                    self._commanded_q = current_config.copy()

                t0 = time.perf_counter()

                # ---- IK rate limit: prevent solve backlog ----
                # If XR input arrives faster than 30Hz, skip the solve
                # to avoid building a queue of stale IK results.
                if deadman_active and state is not None:
                    if t0 - self._last_ik_time < self._min_ik_interval:
                        self._ik_skips += 1
                        continue
                    self._last_ik_time = t0

                if deadman_active:
                    self.state_container["ee_absolute_targets"] = None
                    if self.controller.get_mode() != ControlMode.TELEOP:
                        self.controller.set_mode(ControlMode.TELEOP)
                    if state is None:
                        self.state_container["solve_time"] = 0.0
                        self.state_container["active"] = self.controller.active
                        continue
                    # Use hardware actual position as IK seed to prevent
                    # position jumps caused by drift between commanded and
                    # actual joint state.
                    if hw_q_for_seed is not None:
                        ik_seed = hw_q_for_seed
                    elif self._last_ik_output is not None:
                        ik_seed = self._last_ik_output
                    else:
                        ik_seed = current_config
                    new_config = np.array(self.controller.step(state, ik_seed))
                else:
                    if self.controller.get_mode() != ControlMode.EE_ABSOLUTE:
                        self.controller.set_mode(ControlMode.EE_ABSOLUTE)
                    targets = self.state_container.get("ee_absolute_targets")
                    if targets is None:
                        self.state_container["solve_time"] = 0.0
                        self.state_container["active"] = self.controller.active
                        continue
                    self.state_container["ee_absolute_targets"] = None
                    new_config = np.array(
                        self.controller.submit_ee_absolute_targets(
                            targets, current_config
                        )
                    )
                dt = time.perf_counter() - t0

                self.state_container["solve_time"] = dt
                self.state_container["active"] = self.controller.active
                is_active = self.controller.active

                if not was_active and is_active:
                    self._last_ik_output = None
                    self._safe_log_info("IK engagement started")

                # Check for invalid values (NaN or Inf)
                if not np.all(np.isfinite(new_config)):
                    self._nan_count += 1
                    if self._nan_count <= 3 or self._nan_count % 50 == 0:
                        self._safe_log_warn(
                            f"IK returned invalid values (count={self._nan_count}), "
                            f"holding current position"
                        )
                    self._send_config_to_controllers(current_config)
                    self.controller.reset()
                    continue

                self._last_ik_output = new_config.copy()

                # ---- Control is now self-contained in IKController.step() ----
                #    step() already applies: velocity clamp + damping control.
                #    No external limiters applied here to avoid control stacking.
                target = new_config

                # Apply drift limiting (safety net only, very permissive)
                with self.q_lock:
                    hw_q = self.state_container.get("hw_q")
                if hw_q is not None:
                    drift = target - hw_q
                    drift_mag = float(np.max(np.abs(drift)))
                    # Keep drift gate wide (protection only, not active control)
                    if drift_mag > self._max_drift:
                        target = hw_q + drift * (self._max_drift / drift_mag)

                # Calculate actual delta for logging
                delta = target - current_config
                max_abs_delta = float(np.max(np.abs(delta)))

                config_changed = max_abs_delta > self._min_joint_delta
                if config_changed:
                    # Rate limit: 30Hz servo
                    now_t = time.perf_counter()
                    if now_t - self._last_publish_time < self._min_publish_interval:
                        self._skipped_frames += 1
                        continue
                    self._last_publish_time = now_t

                    # Detect loop overrun (solve+publish took longer than interval)
                    if self._traj_pub_count > 0 and (now_t - t0_start) > self._min_publish_interval:
                        self._loop_overruns += 1

                    self._commanded_q = target.copy()
                    with self.q_lock:
                        self.state_container["q"] = target

                    self._send_config_to_controllers(
                        target,
                    )

                    self._traj_pub_count += 1
                    if now_t - self._last_log_time > 2.0:
                        # Compute actual publish rate since last log
                        elapsed = now_t - self._last_log_time
                        pub_hz = (self._traj_pub_count - self._last_traj_count) / elapsed if elapsed > 0 else 0
                        self._last_traj_count = self._traj_pub_count

                        trk_err = 0.0
                        if hw_q is not None:
                            trk_err = float(np.max(np.abs(target - hw_q)))
                        self._safe_log_info(
                            f"[fwd] pub={self._traj_pub_count}, " +
                            f"pub_hz={pub_hz:.1f}, " +
                            f"delta={max_abs_delta:.4f}, " +
                            f"trk_err={trk_err:.4f}, " +
                            f"solve={dt * 1000:.1f}ms, " +
                            f"skip={self._skipped_frames}, " +
                            f"ik_skip={self._ik_skips}, " +
                            f"overrun={self._loop_overruns}, " +
                            f"ctl=damping"
                        )
                        self._last_log_time = now_t
                elif is_active and deadman_active:
                    pass

            except Exception as e:
                import traceback
                self._safe_log_error(f"Error in IK Worker: {e}\n{traceback.format_exc()}")
        self._safe_log_info("IK Worker stopped.")


def main():
    cli = tyro.cli(Ros2CLI)

    # Configure JAX only if in IK mode
    if cli.mode == "ik":
        ensure_ik_dependencies()

    if cli.list_robots:
        list_robots_or_exit()
        return

    # 1. Initialize ROS2
    ensure_ros_available()
    rclpy.init(args=["--ros-args"] + cli.ros_args)
    node = TeleopNode(cli)

    # 2. Remove Loguru's default handler
    logger.remove()

    # 3. Add the ROS 2 bridge as a sink
    bridge = RosBridgeHandler(node)
    logger.add(bridge.write, format="{message}", level="INFO")

    # 4. Add back a styled console sink for local output
    logger.add(
        sys.stderr,
        colorize=True,
        format="<green>{time}</green> <level>{message}</level>",
        level="INFO",
    )

    # --- Mode Setup ---
    robot = None
    solver = None
    controller = None
    ik_worker = None
    q_lock = threading.Lock()
    shutdown_event = threading.Event()  # Global shutdown gate
    state_container: dict[str, Any] = {
        "active": False,
        "solve_time": 0.0,
        "xr_state": None,
        "shutdown_event": shutdown_event,
    }

    # ---- Safe publish / logger guards ----
    # All publish/log in this scope must pass through these to
    # avoid "publisher's context is invalid" after rclpy.shutdown().
    def _safe_publish(pub, msg):
        if shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            pub.publish(msg)
        except Exception:
            pass

    def _safe_log_info(msg: str):
        if shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            node.get_logger().info(msg)
        except Exception:
            pass

    def _safe_log_warn(msg: str):
        if shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            node.get_logger().warning(msg)
        except Exception:
            pass

    def _safe_log_error(msg: str):
        if shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            node.get_logger().error(msg)
        except Exception:
            pass

    if node.cli.mode == "ik":
        # Import IK modules only when needed
        try:
            from teleop_xr.ik.solver import PyrokiSolver
            from teleop_xr.ik.controller import IKController
        except ImportError as e:
            node.get_logger().error(
                f"IK dependencies not installed: {e}. Install with: pip install 'teleop-xr[ik]'"
            )
            sys.exit(1)

        robot_cls = load_robot_class(node.cli.robot_class or None)
        robot_args = node.cli.robot_args_dict

        urdf_string = None
        if not node.cli.no_urdf_topic:
            urdf_string = get_urdf_from_topic(
                node, node.cli.urdf_topic, node.cli.urdf_timeout
            )

        if urdf_string:
            robot_args["urdf_string"] = urdf_string

        node.get_logger().info(
            f"Initializing {robot_cls.__name__} with args: {robot_args}"
        )
        robot = robot_cls(**robot_args)

        # Load centralized configuration
        config = get_config()
        
        # IK solver parameters
        solver = PyrokiSolver(
            robot, 
            max_iterations=config.ik_max_iterations,
            gtol=config.ik_gtol,
            ftol=config.ik_ftol
        )

        # Filter weights
        controller = IKController(robot, solver, filter_weights=config.filter_weights)
        controller.set_mode("ee_absolute")
        state_container["q"] = np.zeros(len(robot.actuated_joint_names))
        state_container["deadman_active"] = False
        state_container["ee_absolute_targets"] = None

        # ROS2 Pub/Sub for IK
        publish_groups = build_publish_groups(node, robot, node.cli)

        def joint_state_callback(msg: JointState):
            with q_lock:
                current_q = state_container["q"].copy()
                prev_hw = state_container.get("hw_q")
            
            actuated_names = robot.actuated_joint_names
            
            # 预构建名称到索引的映射以提高性能 O(n+m) → O(n)
            name_to_idx = {name: i for i, name in enumerate(msg.name)}
            
            hw_q = prev_hw.copy() if prev_hw is not None else np.zeros(len(actuated_names))
            for i, name in enumerate(actuated_names):
                if name in name_to_idx:
                    idx = name_to_idx[name]
                    current_q[i] = msg.position[idx]
                    hw_q[i] = msg.position[idx]
            
            with q_lock:
                state_container["q"] = current_q
                state_container["hw_q"] = hw_q

            if ik_worker and ik_worker.teleop and ik_worker.teleop_loop:
                joint_dict = dict(
                    zip(actuated_names, [float(val) for val in current_q])
                )
                asyncio.run_coroutine_threadsafe(
                    ik_worker.teleop.publish_joint_state(joint_dict),
                    ik_worker.teleop_loop,
                )

        node.create_subscription(JointState, "/joint_states", joint_state_callback, 10)

        def ee_absolute_callback(msg: PoseArray):
            try:
                if state_container.get("deadman_active", False):
                    return
                targets = pose_array_to_absolute_targets(robot, msg)
                if ik_worker is not None:
                    ik_worker.update_absolute_targets(targets)
            except ValueError as exc:
                node.get_logger().warning(f"ee_absolute command rejected: {exc}")

        node.create_subscription(
            PoseArray, node.cli.ee_absolute_topic, ee_absolute_callback, 10
        )
        ik_worker = IKWorker(
            controller,
            robot,
            publish_groups,
            state_container,
            node,
            config=config,
            q_lock=q_lock,
        )
        # NOTE: ik_worker.start() is called after the server setup, inside the try/finally block.
    else:
        node.get_logger().info("ROS2 Node starting in Teleop mode")

    # Gripper bridge (optional, for bimanual robots with separate gripper controllers)
    gripper_bridge: Optional[GripperBridge] = None
    if node.cli.left_gripper_topic or node.cli.right_gripper_topic:
        gripper_bridge = GripperBridge(
            node, node.cli.left_gripper_topic, node.cli.right_gripper_topic
        )
        # Open grippers on startup so they start in a known open state
        node.get_logger().info("Opening grippers on startup...")
        gripper_bridge.open_grippers(timeout_sec=10.0)

    # Merge topics
    topics = {}
    if node.cli.head_topic:
        topics["head"] = node.cli.head_topic
    if node.cli.wrist_left_topic:
        topics["wrist_left"] = node.cli.wrist_left_topic
    if node.cli.wrist_right_topic:
        topics["wrist_right"] = node.cli.wrist_right_topic
    topics.update(node.cli.extra_streams)

    video_sources = {}
    for key, topic in topics.items():
        source = ExternalVideoSource()
        ROSImageToVideoSource(node, topic, source)
        video_sources[key] = source

    # Create config dict for camera views
    camera_views = {k: {"device": topic} for k, topic in topics.items()}

    robot_vis = None
    if node.cli.mode == "ik" and robot:
        robot_vis = robot.get_vis_config()

    settings = TeleopSettings(
        host=node.cli.host,
        port=node.cli.port,
        input_mode=node.cli.input_mode,
        camera_views=camera_views,
        robot_vis=robot_vis,
    )

    teleop = Teleop(
        settings=settings,
        video_sources=video_sources,
    )

    if ik_worker:
        ik_worker.teleop = teleop

    broadcaster = TransformBroadcaster(node)

    publishers = {}

    def get_publisher(msg_type, topic):
        if topic not in publishers:
            publishers[topic] = node.create_publisher(msg_type, topic, 1)
        return publishers[topic]

    def publish_pose(topic, pose_dict, stamp, child_frame_id, tf_stamp):
        if not pose_dict:
            return
        mat = pose_dict_to_matrix(pose_dict)
        if mat is None:
            return
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = node.cli.frame_id
        msg.pose = matrix_to_pose_msg(mat)
        _safe_publish(get_publisher(PoseStamped, topic), msg)

        tf = TransformStamped()
        tf.header.stamp = tf_stamp  # Use PC timestamp for TF
        tf.header.frame_id = node.cli.frame_id
        tf.child_frame_id = child_frame_id
        tf.transform.translation.x = msg.pose.position.x
        tf.transform.translation.y = msg.pose.position.y
        tf.transform.translation.z = msg.pose.position.z
        tf.transform.rotation = msg.pose.orientation
        broadcaster.sendTransform(tf)

    def publish_joy(topic, joy_data, stamp):
        buttons, axes = joy_data
        msg = Joy()
        msg.header.stamp = stamp
        msg.header.frame_id = node.cli.frame_id
        msg.buttons = buttons
        msg.axes = axes
        _safe_publish(get_publisher(Joy, topic), msg)

    def publish_hand(device, stamp):
        handed = device.get("handedness", "none")
        joints_dict = device.get("joints", {})
        if not joints_dict:
            return

        pose_array = PoseArray()
        pose_array.header.stamp = stamp
        pose_array.header.frame_id = node.cli.frame_id

        for joint_name in XR_HAND_JOINTS:
            joint_pose_dict = joints_dict.get(joint_name)
            mat = pose_dict_to_matrix(joint_pose_dict)
            if mat is None:
                continue
            pose_msg = matrix_to_pose_msg(mat)
            pose_array.poses.append(pose_msg)

            if node.cli.publish_hand_tf:
                tf = TransformStamped()
                tf.header.stamp = stamp
                tf.header.frame_id = node.cli.frame_id
                tf.child_frame_id = f"xr/hand_{handed}/{joint_name}"
                tf.transform.translation.x = pose_msg.position.x
                tf.transform.translation.y = pose_msg.position.y
                tf.transform.translation.z = pose_msg.position.z
                tf.transform.rotation = pose_msg.orientation
                broadcaster.sendTransform(tf)

        _safe_publish(get_publisher(PoseArray, f"xr/hand_{handed}/joints"), pose_array)

    event_processor = EventProcessor(EventSettings())

    def publish_button_event(event: ButtonEvent):
        try:
            msg = String()
            msg.data = json.dumps(asdict(event))
            _safe_publish(get_publisher(String, f"xr/events/{event.type.value}"), msg)
        except Exception as exc:
            node.get_logger().warning(f"publish_button_event error: {exc}")

    event_processor.on_button_down(callback=publish_button_event)
    event_processor.on_button_up(callback=publish_button_event)
    event_processor.on_double_press(callback=publish_button_event)
    event_processor.on_long_press(callback=publish_button_event)

    def teleop_xr_state_callback(_pose, xr_state):
        # ---- GLOBAL SHUTDOWN GATE: must return before any publish ----
        if shutdown_event.is_set():
            return
        if not rclpy.ok():
            return
        try:
            # Capture the current event loop for ik_worker if not already set
            if ik_worker and ik_worker.teleop_loop is None:
                try:
                    loop = asyncio.get_running_loop()
                    ik_worker.set_teleop_loop(loop)
                except RuntimeError:
                    pass

            # Process events
            event_processor.process(_pose, xr_state)

            # Parse state for IK and container
            xr_data = xr_state.get("data", xr_state)
            state = XRState.model_validate(xr_data)
            state_container["xr_state"] = state
            if controller is not None:
                state_container["deadman_active"] = controller._check_deadman(state)

            if ik_worker:
                ik_worker.update_state(state)

            ms = xr_state.get("timestamp_unix_ms") if xr_state else None
            stamp = (
                ms_to_time(ms) if ms is not None else node.get_clock().now().to_msg()
            )
            # Use PC timestamp for TF to avoid lag from headset/PC time difference
            tf_stamp = node.get_clock().now().to_msg()

            # Publish fetch latency if available
            fetch_latency = xr_state.get("fetch_latency_ms") if xr_state else None
            if fetch_latency is not None:
                latency_msg = Float64()
                latency_msg.data = float(fetch_latency)
                _safe_publish(get_publisher(Float64, "xr/fetch_latency_ms"), latency_msg)

            left_trigger = 0.0
            right_trigger = 0.0

            for device in xr_state.get("devices", []) if xr_state else []:
                role = device.get("role")
                handed = device.get("handedness", "none")

                if role == "head":
                    publish_pose(
                        "xr/head/pose",
                        device.get("pose"),
                        stamp,
                        "xr/head",
                        tf_stamp,
                    )

                if role == "controller":
                    publish_pose(
                        f"xr/controller_{handed}/pose",
                        device.get("gripPose"),
                        stamp,
                        f"xr/controller_{handed}/pose",
                        tf_stamp,
                    )

                    gamepad = device.get("gamepad")
                    joy_payload, touched = build_joy(gamepad)
                    if joy_payload:
                        publish_joy(f"xr/controller_{handed}/joy", joy_payload, stamp)
                    if touched:
                        publish_joy(
                            f"xr/controller_{handed}/joy_touched",
                            (touched, []),
                            stamp,
                        )

                    if gripper_bridge and gamepad:
                        buttons = gamepad.get("buttons", [])
                        if buttons:
                            val = float(buttons[0].get("value", 0.0))
                            if handed == "left":
                                left_trigger = val
                            elif handed == "right":
                                right_trigger = val

                if role == "hand":
                    publish_hand(device, stamp)

            if gripper_bridge:
                gripper_bridge.update(left_trigger, right_trigger)
        except Exception as exc:
            _safe_log_warn(f"xr_state callback error: {exc}")

    teleop.subscribe(teleop_xr_state_callback)

    # Start ROS spin thread (safe: checks shutdown_event + rclpy.ok())
    def _ros_spin_loop():
        while rclpy.ok() and not shutdown_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    threading.Thread(target=_ros_spin_loop, daemon=True).start()

    # Run teleop server in a daemon thread; Ctrl+C reaches main thread.
    teleop_thread = threading.Thread(target=teleop.run, daemon=True)
    teleop_thread.start()

    try:
        ik_worker.start()
        ik_worker.join()
    except KeyboardInterrupt:
        pass
    finally:
        # ---- STRICT SHUTDOWN ORDER (rclpy.shutdown MUST be last) ----
        # 0. Global shutdown gate: stops ALL callbacks/publishes immediately
        shutdown_event.set()

        # 1. Stop websocket server (stop accepting new XR data)
        teleop.stop()

        # 2. Stop IK worker loop (cease all command publishing)
        ik_worker.running = False

        # 3. Wait for uvicorn server to fully exit (max 2s)
        teleop_thread.join(timeout=2)

        # 4. Wait for IK worker to drain and exit
        if ik_worker.is_alive():
            ik_worker.join(timeout=1)

        # 5. ONLY NOW shutdown ROS — no more callbacks in flight
        rclpy.shutdown()


if __name__ == "__main__":
    main()
