import time

import jax.numpy as jnp
import jaxlie
import numpy as np
from loguru import logger
from teleop_xr.utils.filter import WeightedMovingFilter, OneEuroPoseFilter
from teleop_xr.messages import XRState, XRDeviceRole, XRHandedness, XRPose
from teleop_xr.ik.robot import BaseRobot
from teleop_xr.ik.solver import PyrokiSolver
from teleop_xr.ik.commands import DeltaPose, EEDeltaCommand, EEAbsoluteCommand
from teleop_xr.ik.control_mode import ControlMode


class IKController:
    """
    High-level controller for teleoperation using IK.

    This class manages the transition between idle and active teleoperation,
    handles XR device snapshots for relative motion, and coordinates between
    the robot model, IK solver, and optional output filtering.
    """

    robot: BaseRobot
    solver: PyrokiSolver | None
    active: bool
    snapshot_xr: dict[str, jaxlie.SE3]
    snapshot_robot: dict[str, jaxlie.SE3]
    filter: WeightedMovingFilter | None
    _warned_unsupported: set[str]
    _mode: ControlMode

    def __init__(
        self,
        robot: BaseRobot,
        solver: PyrokiSolver | None = None,
        filter_weights: np.ndarray | None = None,
    ):
        """
        Initialize the IK controller.

        Args:
            robot: The robot model.
            solver: The IK solver. If None, step() will return current_config.
            filter_weights: Optional weights for a WeightedMovingFilter on joint outputs.
        """
        self.robot = robot
        self.solver = solver
        self.active = False
        self._warned_unsupported = set()
        self._mode = ControlMode.TELEOP

        # Snapshots
        self.snapshot_xr = {}
        self.snapshot_robot = {}

        # Filter for joint configuration
        self.filter = None
        if filter_weights is not None:
            # We'll initialize the filter when we know the data size (from default config)
            default_config = self.robot.get_default_config()
            self.filter = WeightedMovingFilter(
                filter_weights, data_size=len(default_config)
            )

        # ---- Stability control state ----
        self._last_config: np.ndarray | None = None
        self._last_config_prev: np.ndarray | None = None
        self._step_time: float | None = None
        self._last_target: np.ndarray | None = None
        self._wrist_indices: list[int] | None = None

        # Adaptive velocity scaling: track hand speed for responsive following
        self._prev_hand_poses: dict[str, jaxlie.SE3] = {}
        self._prev_hand_time: float = 0.0
        self._hand_speed: float = 0.0
        self._vel_scale_log_time: float = 0.0

        # ---- XR pose One Euro Filters (per-frame, strict side isolation) ----
        # One filter per supported frame prevents cross-talk between
        # left/right hands (each hand must only control its own arm).
        self._pose_filters: dict[str, OneEuroPoseFilter] = {
            frame: OneEuroPoseFilter(
                min_cutoff=4.0,
                beta=0.15,
                d_cutoff=1.0,
            )
            for frame in self.robot.supported_frames
        }

    def get_mode(self) -> ControlMode:
        """Return the active IK control mode."""

        return self._mode

    def set_mode(self, mode: ControlMode | str) -> None:
        """Switch control modes and clear teleop/controller state for the new mode."""

        next_mode = ControlMode(mode)
        if next_mode == self._mode:
            return

        self._mode = next_mode
        self.active = False
        self.snapshot_xr = {}
        self.snapshot_robot = {}
        self._last_config = None
        self._last_config_prev = None
        self._last_target = None
        self._step_time = None
        for f in self._pose_filters.values():
            f.reset()
        if self.filter is not None:
            self.filter.reset()

    def _pose_to_se3(self, pose: DeltaPose) -> jaxlie.SE3:
        translation = jnp.array(
            [
                pose.position.get("x", 0.0),
                pose.position.get("y", 0.0),
                pose.position.get("z", 0.0),
            ]
        )
        rotation = jaxlie.SO3(
            wxyz=jnp.array(
                [
                    pose.orientation.get("w", 1.0),
                    pose.orientation.get("x", 0.0),
                    pose.orientation.get("y", 0.0),
                    pose.orientation.get("z", 0.0),
                ]
            )
        )
        return jaxlie.SE3.from_rotation_and_translation(rotation, translation)

    def _compose_delta_target(
        self, current: jaxlie.SE3, delta: jaxlie.SE3
    ) -> jaxlie.SE3:
        t_new = current.translation() + delta.translation()
        q_new = delta.rotation() @ current.rotation()
        return jaxlie.SE3.from_rotation_and_translation(q_new, t_new)

    def submit_ee_delta(
        self, command: EEDeltaCommand | dict[str, object], q_current: np.ndarray
    ) -> np.ndarray:
        """Apply a relative end-effector command while in `ee_delta` mode."""

        if self._mode != ControlMode.EE_DELTA:
            raise RuntimeError("ee_delta command rejected while not in ee_delta mode")

        if self.solver is None:
            return q_current

        ee_command = (
            command
            if isinstance(command, EEDeltaCommand)
            else EEDeltaCommand.model_validate(command)
        )
        if ee_command.frame not in self.robot.supported_frames:
            raise ValueError(
                f"Frame '{ee_command.frame}' is not supported by robot frames {self.robot.supported_frames}"
            )

        current_fk = self.robot.forward_kinematics(jnp.asarray(q_current))
        if ee_command.frame not in current_fk:
            raise ValueError(
                f"Frame '{ee_command.frame}' missing from forward kinematics"
            )

        targets: dict[str, jaxlie.SE3 | None] = {
            "left": current_fk.get("left"),
            "right": current_fk.get("right"),
            "head": current_fk.get("head"),
        }
        delta = self._pose_to_se3(ee_command.delta_pose)
        targets[ee_command.frame] = self._compose_delta_target(
            current_fk[ee_command.frame], delta
        )

        new_config_jax = self.solver.solve(
            targets["left"],
            targets["right"],
            targets["head"],
            jnp.asarray(q_current),
        )
        new_config = np.array(new_config_jax)

        if self.filter is not None:
            self.filter.add_data(new_config)
            if self.filter.data_ready():
                return self.filter.filtered_data

        return new_config

    def submit_ee_absolute(
        self, command: EEAbsoluteCommand | dict[str, object], q_current: np.ndarray
    ) -> np.ndarray:
        """Apply an absolute end-effector target while in `ee_absolute` mode."""

        ee_command = (
            command
            if isinstance(command, EEAbsoluteCommand)
            else EEAbsoluteCommand.model_validate(command)
        )

        return self.submit_ee_absolute_targets(
            {ee_command.frame: ee_command.target_pose}, q_current
        )

    def submit_ee_absolute_targets(
        self,
        target_poses: dict[str, DeltaPose | dict[str, object]],
        q_current: np.ndarray,
    ) -> np.ndarray:
        """Apply multiple absolute end-effector targets while in `ee_absolute` mode."""

        if self._mode != ControlMode.EE_ABSOLUTE:
            raise RuntimeError(
                "ee_absolute command rejected while not in ee_absolute mode"
            )

        if self.solver is None:
            return q_current

        current_fk = self.robot.forward_kinematics(jnp.asarray(q_current))

        targets: dict[str, jaxlie.SE3 | None] = {
            "left": current_fk.get("left"),
            "right": current_fk.get("right"),
            "head": current_fk.get("head"),
        }

        for frame, target_pose in target_poses.items():
            if frame not in self.robot.supported_frames:
                raise ValueError(
                    f"Frame '{frame}' is not supported by robot frames {self.robot.supported_frames}"
                )
            if frame not in current_fk:
                raise ValueError(f"Frame '{frame}' missing from forward kinematics")

            pose = (
                target_pose
                if isinstance(target_pose, DeltaPose)
                else DeltaPose.model_validate(target_pose)
            )
            targets[frame] = self._pose_to_se3(pose)

        new_config_jax = self.solver.solve(
            targets["left"],
            targets["right"],
            targets["head"],
            jnp.asarray(q_current),
        )
        new_config = np.array(new_config_jax)

        if self.filter is not None:
            self.filter.add_data(new_config)
            if self.filter.data_ready():
                return self.filter.filtered_data

        return new_config

    def xr_pose_to_se3(self, pose: XRPose) -> jaxlie.SE3:
        """
        Convert an XRPose to a jaxlie SE3 object.

        Args:
            pose: The XR pose to convert.

        Returns:
            jaxlie.SE3: The converted pose.
        """
        translation = jnp.array(
            [pose.position["x"], pose.position["y"], pose.position["z"]]
        )
        rotation = jaxlie.SO3(
            wxyz=jnp.array(
                [
                    pose.orientation["w"],
                    pose.orientation["x"],
                    pose.orientation["y"],
                    pose.orientation["z"],
                ]
            )
        )
        return jaxlie.SE3.from_rotation_and_translation(rotation, translation)

    def compute_teleop_transform(
        self, t_ctrl_curr: jaxlie.SE3, t_ctrl_init: jaxlie.SE3, t_ee_init: jaxlie.SE3
    ) -> jaxlie.SE3:
        """
        Compute the target robot pose based on XR controller motion.

        Translation delta is applied in the world frame (user moves hand
        forward → EE moves forward regardless of EE orientation).

        Rotation delta is applied in the body frame: the rotation from
        controller-init to controller-current is expressed in the
        controller's own body frame, then applied to the EE in the EE's
        body frame.  This ensures that rolling/pitching/yawing the VR
        controller maps to the corresponding rotation of the gripper,
        independent of the EE's absolute orientation in the world.
        """
        t_delta_ros = t_ctrl_curr.translation() - t_ctrl_init.translation()
        t_delta_robot = self.robot.ros_to_base @ t_delta_ros

        q_delta_body = t_ctrl_init.rotation().inverse() @ t_ctrl_curr.rotation()

        R_c2e = self.robot.ctrl_to_ee_rotation
        q_delta_ee = R_c2e @ q_delta_body @ R_c2e.inverse()

        t_new = t_ee_init.translation() + t_delta_robot
        q_new = t_ee_init.rotation() @ q_delta_ee

        return jaxlie.SE3.from_rotation_and_translation(q_new, t_new)

    def _get_device_poses(self, state: XRState) -> dict[str, jaxlie.SE3]:
        """
        Extract poses for relevant XR devices from the current state.
        """
        poses = {}
        supported = self.robot.supported_frames
        for device in state.devices:
            frame_name = None
            pose_data = None
            if device.role == XRDeviceRole.CONTROLLER:
                if device.handedness == XRHandedness.LEFT and device.gripPose:
                    frame_name = "left"
                    pose_data = device.gripPose
                elif device.handedness == XRHandedness.RIGHT and device.gripPose:
                    frame_name = "right"
                    pose_data = device.gripPose
            elif device.role == XRDeviceRole.HEAD and device.pose:
                frame_name = "head"
                pose_data = device.pose

            if frame_name and pose_data is not None:
                if frame_name in supported:
                    poses[frame_name] = self.xr_pose_to_se3(pose_data)
                elif frame_name not in self._warned_unsupported:
                    logger.warning(
                        f"[IKController] Warning: Frame '{frame_name}' is available in XRState but not supported by robot. Skipping."
                    )
                    self._warned_unsupported.add(frame_name)
        return poses

    def _check_deadman(self, state: XRState) -> bool:
        """
        Check if the deadman switch (usually trigger or grip) is engaged on both controllers.
        """
        left_squeezed = False
        right_squeezed = False
        for device in state.devices:
            if device.role == XRDeviceRole.CONTROLLER:
                is_squeezed = (
                    device.gamepad is not None
                    and len(device.gamepad.buttons) > 1
                    and device.gamepad.buttons[1].pressed
                )
                if device.handedness == XRHandedness.LEFT:
                    left_squeezed = is_squeezed
                elif device.handedness == XRHandedness.RIGHT:
                    right_squeezed = is_squeezed
        return left_squeezed and right_squeezed

    def reset(self) -> None:
        """
        Resets the controller state, forcing it to re-take snapshots on the next step.
        """
        self.active = False
        self.snapshot_xr = {}
        self.snapshot_robot = {}
        # Reset stability state
        self._last_config = None
        self._last_config_prev = None
        self._last_target = None
        self._step_time = None
        for f in self._pose_filters.values():
            f.reset()
        logger.info("[IKController] Reset triggered")

    def step(self, state: XRState, q_current: np.ndarray) -> np.ndarray:
        """
        Execute one control step: update targets and solve for new joint configuration.

        Stability-first pipeline (for ~80ms IK latency):
          STEP 1  – Pure IK solve (raw output)
          STEP 2  – Velocity clamp by real dt
          STEP 3  – Damping control (toward critical damping)
          STEP 4  – (Optional) weak delay compensation

        Args:
            state: The current XR state from the headset.
            q_current: The current joint configuration of the robot.

        Returns:
            np.ndarray: The new (stability-filtered) joint configuration.
        """
        if self._mode != ControlMode.TELEOP:
            return q_current

        is_deadman_active = self._check_deadman(state)
        curr_xr_poses = self._get_device_poses(state)

        # ---- One Euro Filter on XR poses (per-frame, no cross-talk) ----
        now = time.perf_counter()
        for k in list(curr_xr_poses.keys()):
            if k in self._pose_filters:
                curr_xr_poses[k] = self._pose_filters[k].filter(curr_xr_poses[k], now)

        required_keys = self.robot.supported_frames
        has_all_poses = all(k in curr_xr_poses for k in required_keys)

        if is_deadman_active and has_all_poses:
            if not self.active:
                # ── Engagement transition ──
                self.active = True
                self.snapshot_xr = curr_xr_poses

                fk_poses = self.robot.forward_kinematics(jnp.asarray(q_current))
                self.snapshot_robot = {k: fk_poses[k] for k in required_keys}

                # Init stability state
                self._last_config = q_current.copy()
                self._last_config_prev = q_current.copy()
                self._last_target = q_current.copy()
                self._step_time = time.perf_counter()

                # Detect wrist joint indices from actuated joint names
                if self._wrist_indices is None:
                    self._wrist_indices = [
                        i for i, name in enumerate(self.robot.actuated_joint_names)
                        if "joint6" in name or "joint7" in name
                    ]

                logger.info(f"[IKController] Engaged.")
                return q_current

            # ── Active control ──
            target_L: jaxlie.SE3 | None = None
            target_R: jaxlie.SE3 | None = None
            target_Head: jaxlie.SE3 | None = None

            if "left" in required_keys:
                target_L = self.compute_teleop_transform(
                    curr_xr_poses["left"],
                    self.snapshot_xr["left"],
                    self.snapshot_robot["left"],
                )
            if "right" in required_keys:
                target_R = self.compute_teleop_transform(
                    curr_xr_poses["right"],
                    self.snapshot_xr["right"],
                    self.snapshot_robot["right"],
                )
            if "head" in required_keys:
                target_Head = self.compute_teleop_transform(
                    curr_xr_poses["head"],
                    self.snapshot_xr["head"],
                    self.snapshot_robot["head"],
                )

            # ---- Adaptive velocity scaling ----
            # Compute per-hand speed from One-Euro-filtered poses.
            # Faster hand motion → higher velocity limit → better following.
            speeds = []
            now_av = time.perf_counter()
            for side in ("left", "right"):
                if side in curr_xr_poses and side in self._prev_hand_poses:
                    dt_hand = now_av - self._prev_hand_time
                    if dt_hand > 0.001:
                        dpos = float(
                            np.linalg.norm(
                                np.array(curr_xr_poses[side].translation())
                                - np.array(self._prev_hand_poses[side].translation())
                            )
                        )
                        speeds.append(dpos / dt_hand)
                self._prev_hand_poses[side] = curr_xr_poses[side]
            self._prev_hand_time = now_av

            if speeds:
                # Use the faster hand as the primary driver
                self._hand_speed = max(speeds)
            else:
                self._hand_speed = 0.0

            if self.solver is not None:
                # =======================================================
                #  STEP 1: Pure IK solve
                # =======================================================
                q_jax = jnp.asarray(q_current)
                raw_config_jax = self.solver.solve(
                    target_L, target_R, target_Head, q_jax,
                )
                raw_config = np.array(raw_config_jax)
                self._last_target = raw_config.copy()

                # =======================================================
                #  STEP 1.5: IK jump clamp
                #     Prevent single-frame IK output discontinuities
                #     that can cause transient spikes before the
                #     velocity clamp engages.
                # =======================================================
                max_jump = 0.15  # rad

                delta_ik = raw_config - self._last_config
                delta_ik = np.clip(delta_ik, -max_jump, max_jump)
                raw_config = self._last_config + delta_ik

                # =======================================================
                #  STEP 2: Velocity clamp (rate-limiter on joints)
                # =======================================================
                now = time.perf_counter()
                dt = now - self._step_time
                self._step_time = now
                dt = float(np.clip(dt, 0.001, 0.2))

                # Adaptive velocity scaling: faster hand → faster arm.
                # hand_speed is m/s (computed from filtered XR poses above).
                # gain ≈ 2.0: 0.5 m/s hand → 1.6x vel (3.2 rad/s cap).
                gain = 1.8
                vel_scale_raw = 0.6 + self._hand_speed * gain
                vel_scale = float(np.clip(vel_scale_raw, 0.6, 2.5))
                base_max_joint_vel = 2.0  # rad/s
                max_joint_vel = base_max_joint_vel * vel_scale

                max_step = max_joint_vel * dt

                # Debug log every 2 s
                if now - self._vel_scale_log_time > 2.0:
                    logger.debug(
                        f"[vel_scale] hand_speed={self._hand_speed:.3f} m/s  "
                        f"vel_scale={vel_scale:.2f}x  "
                        f"max_joint_vel={max_joint_vel:.2f} rad/s"
                    )
                    self._vel_scale_log_time = now

                # Per-joint max_step: wrist joints (joint6/joint7)
                # get a wider velocity window to prevent wrist droop.
                max_step_array = np.full_like(raw_config, max_step)
                wrist_scale = 1.8
                if self._wrist_indices:
                    max_step_array[self._wrist_indices] *= wrist_scale

                delta_raw = raw_config - self._last_config
                delta_clipped = np.clip(delta_raw, -max_step_array, max_step_array)
                new_config = self._last_config + delta_clipped

                # =======================================================
                #  STEP 3: Damping control
                #     Pull toward target (alpha) while opposing
                #     the previous velocity (damping).  Tuned for
                #     ~critical damping under ~80 ms IK latency.
                #     Adaptive damping: light for near-static,
                #     medium for slow motion, heavy for fast motion.
                # =======================================================
                alpha = 0.5  # tracking gain

                dq = self._last_config - self._last_config_prev
                vel = float(np.max(np.abs(dq)))

                if vel < 0.03:
                    damping = 0.22
                elif vel < 0.10:
                    damping = 0.35
                else:
                    damping = 0.50

                new_config = (
                    self._last_config
                    + alpha * (new_config - self._last_config)
                    - damping * dq
                )

                # Update state
                self._last_config_prev = self._last_config.copy()
                self._last_config = new_config.copy()

                # =======================================================
                #  STEP 4 (OPTIONAL): Weak delay compensation
                #     Uncomment only after STEP 1-3 proven stable.
                # =======================================================
                # v = (new_config - self._last_target) / dt
                # new_config = new_config + v * 0.05

                return new_config

            return q_current
        else:
            if self.active:
                # ── Disengagement freeze ──
                self.active = False

                # Hold current output pose to prevent jumps
                hold_q = (
                    self._last_config.copy()
                    if self._last_config is not None
                    else q_current
                )

                # Clear all control history
                self._last_config = None
                self._last_config_prev = None
                self._last_target = None
                self._step_time = None

                # FREEZE filter state — DON'T reset.
                # Resetting causes a pose jump on re-engage because the
                # filter loses its history and restarts at the raw input.
                # Only hard reset() or set_mode() should clear filter state.

                logger.info(f"[IKController] Disengaged (freeze filter).")
                return hold_q
            return q_current
