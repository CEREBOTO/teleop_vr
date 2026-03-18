"""
Joint limiting utilities for smooth teleoperation control.

This module provides smooth joint step limiting inspired by openarmx_teleop_vr_pico
to prevent jerky motion and oscillation during VR teleoperation.
"""

import numpy as np
from typing import Optional
from loguru import logger


class SmoothJointLimiter:
    """
    Smooth joint step limiter with dual speed modes.

    Inspired by openarmx_teleop_vr_pico's step limiting mechanism:
    - Slow mode: Small steps for precision tasks (default)
    - Fast mode: Larger steps for quick movements

    The limiter uses soft clamping (tanh) instead of hard clipping to avoid
    discontinuities that can cause oscillation.
    """

    def __init__(
        self,
        slow_max_step_deg: float = 1.0,
        fast_max_step_deg: float = 8.0,
        control_rate: float = 100.0,
        softness: float = 0.8,
    ):
        """
        Initialize the joint limiter.

        Args:
            slow_max_step_deg: Maximum joint step in degrees per control cycle
                               when in slow/precision mode. Default 1.0°/cycle.
            fast_max_step_deg: Maximum joint step in degrees per control cycle
                               when in fast mode. Set to 0 to disable limit.
                               Default 8.0°/cycle.
            control_rate: Control loop frequency in Hz. Default 100 Hz.
            softness: Softness factor for smooth clamping (0=hard, 1=soft).
                      Default 0.8.
        """
        self.slow_max_step = np.radians(slow_max_step_deg)
        self.fast_max_step = np.radians(fast_max_step_deg)
        self.control_rate = control_rate
        self.softness = softness
        self._is_full_speed = False

        # Track previous command for velocity estimation
        self._prev_q: Optional[np.ndarray] = None
        self._prev_time: Optional[float] = None

        logger.info(
            f"SmoothJointLimiter initialized: "
            f"slow={slow_max_step_deg}°/cycle, fast={fast_max_step_deg}°/cycle, "
            f"rate={control_rate}Hz, softness={softness}"
        )

    def set_speed_mode(self, is_full_speed: bool) -> None:
        """
        Set the speed mode.

        Args:
            is_full_speed: True for fast mode, False for slow/precision mode.
        """
        if is_full_speed != self._is_full_speed:
            mode = "FAST" if is_full_speed else "SLOW (precision)"
            logger.info(f"Speed mode changed to: {mode}")
        self._is_full_speed = is_full_speed

    @property
    def is_full_speed(self) -> bool:
        return self._is_full_speed

    @property
    def current_max_step(self) -> float:
        """Get the current maximum step based on speed mode."""
        if self._is_full_speed:
            # If fast_max_step is 0, return a large value (effectively no limit)
            return self.fast_max_step if self.fast_max_step > 0 else float('inf')
        return self.slow_max_step

    def limit(
        self,
        current_q: np.ndarray,
        target_q: np.ndarray,
        dt: Optional[float] = None,
    ) -> np.ndarray:
        """
        Apply smooth joint step limiting.

        Args:
            current_q: Current joint configuration.
            target_q: Target joint configuration from IK solver.
            dt: Time step since last command. If None, uses 1/control_rate.

        Returns:
            Limited joint configuration with smooth transitions.
        
        Raises:
            ValueError: If inputs are invalid.
        """
        # Input validation
        if current_q.shape != target_q.shape:
            raise ValueError(f"Shape mismatch: current_q {current_q.shape} vs target_q {target_q.shape}")
        
        if not np.all(np.isfinite(current_q)) or not np.all(np.isfinite(target_q)):
            raise ValueError("Input arrays contain NaN or Inf values")
        
        if dt is not None and dt <= 0:
            raise ValueError(f"dt must be positive, got {dt}")
        delta = target_q - current_q
        max_step = self.current_max_step

        # If no limit (fast mode with 0 limit), return target directly
        if max_step == float('inf'):
            return target_q

        max_abs_delta = np.max(np.abs(delta))

        # Early return if already within limits or negligible difference
        if max_abs_delta <= max_step or max_abs_delta < 1e-9:
            return target_q

        # Apply soft clamping using tanh for smooth transition
        # This avoids the discontinuity of hard clipping
        raw_scale = max_step / max_abs_delta

        if self.softness > 0:
            # Soft clamping: smooth transition near the limit
            # tanh(x) smoothly approaches 1 as x increases
            soft_factor = np.tanh(raw_scale * (1 + self.softness))
            scale = soft_factor
        else:
            # Hard clamping
            scale = raw_scale

        limited_q = current_q + delta * scale

        return limited_q

    def limit_with_velocity(
        self,
        current_q: np.ndarray,
        target_q: np.ndarray,
        max_velocity: Optional[float] = None,
        dt: Optional[float] = None,
    ) -> np.ndarray:
        """
        Apply joint step limiting with velocity consideration.

        This method considers the actual time step for more accurate
        velocity limiting.

        Args:
            current_q: Current joint configuration.
            target_q: Target joint configuration.
            max_velocity: Maximum joint velocity in rad/s. If None, uses
                          current_max_step * control_rate.
            dt: Time step in seconds. If None, uses 1/control_rate.

        Returns:
            Limited joint configuration.
        """
        if dt is None:
            dt = 1.0 / self.control_rate

        if max_velocity is None:
            max_velocity = self.current_max_step * self.control_rate

        delta = target_q - current_q
        max_step_for_dt = max_velocity * dt

        max_abs_delta = np.max(np.abs(delta))

        if max_abs_delta <= max_step_for_dt:
            return target_q

        scale = max_step_for_dt / max_abs_delta

        # Apply soft clamping
        if self.softness > 0:
            scale = np.tanh(scale * (1 + self.softness))

        return current_q + delta * scale

    def reset(self) -> None:
        """Reset internal state."""
        self._prev_q = None
        self._prev_time = None


class CartesianVelocityLimiter:
    """
    Limiter for Cartesian (task-space) velocity.

    Limits the velocity of end-effector motion in Cartesian space
    before IK solving, which can help prevent aggressive motions.
    """

    def __init__(
        self,
        max_linear_velocity: float = 0.5,  # m/s
        max_angular_velocity: float = 1.0,  # rad/s
        max_linear_acceleration: float = 1.0,  # m/s^2
        max_angular_acceleration: float = 2.0,  # rad/s^2
    ):
        """
        Initialize Cartesian velocity limiter.

        Args:
            max_linear_velocity: Maximum linear velocity in m/s.
            max_angular_velocity: Maximum angular velocity in rad/s.
            max_linear_acceleration: Maximum linear acceleration in m/s^2.
            max_angular_acceleration: Maximum angular acceleration in rad/s^2.
        """
        self.max_lin_vel = max_linear_velocity
        self.max_ang_vel = max_angular_velocity
        self.max_lin_acc = max_linear_acceleration
        self.max_ang_acc = max_angular_acceleration

    def limit_twist(
        self,
        v_prev: np.ndarray,
        w_prev: np.ndarray,
        v_desired: np.ndarray,
        w_desired: np.ndarray,
        dt: float = 0.01,
    ) -> tuple[np.ndarray, np.ndarray]:
        """
        Limit velocity with acceleration constraints.

        Args:
            v_prev: Previous linear velocity.
            w_prev: Previous angular velocity.
            v_desired: Desired linear velocity.
            w_desired: Desired angular velocity.
            dt: Time step.

        Returns:
            Tuple of (limited_linear_velocity, limited_angular_velocity).
        """
        # Limit acceleration
        a_lin = v_desired - v_prev
        a_ang = w_desired - w_prev

        # Clamp acceleration
        a_lin = self._clamp_magnitude(a_lin, self.max_lin_acc * dt)
        a_ang = self._clamp_magnitude(a_ang, self.max_ang_acc * dt)

        # Compute new velocity
        v_new = v_prev + a_lin
        w_new = w_prev + a_ang

        # Clamp velocity
        v_new = self._clamp_magnitude(v_new, self.max_lin_vel)
        w_new = self._clamp_magnitude(w_new, self.max_ang_vel)

        return v_new, w_new

    def _clamp_magnitude(self, vec: np.ndarray, max_val: float) -> np.ndarray:
        """Clamp vector magnitude while preserving direction."""
        norm = np.linalg.norm(vec)
        if norm > max_val and norm > 1e-9:
            return vec * (max_val / norm)
        return vec
