from typing import List, Optional, Union
import time

import jax.numpy as jnp
import jaxlie
import numpy as np


class WeightedMovingFilter:
    def __init__(self, weights: Union[List[float], np.ndarray], data_size: int = 14):
        self._window_size: int = len(weights)
        self._weights: np.ndarray = np.array(weights)
        assert np.isclose(np.sum(self._weights), 1.0), (
            "[WeightedMovingFilter] the sum of weights list must be 1.0!"
        )
        self._data_size: int = data_size
        self._filtered_data: Optional[np.ndarray] = None
        self._data_queue: List[np.ndarray] = []

    def _apply_filter(self) -> np.ndarray:
        if len(self._data_queue) < self._window_size:
            return self._data_queue[-1]

        data_array = np.array(self._data_queue)
        temp_filtered_data = np.zeros(self._data_size)
        for i in range(self._data_size):
            temp_filtered_data[i] = np.convolve(
                data_array[:, i], self._weights, mode="valid"
            )[-1]

        return temp_filtered_data

    def reset(self) -> None:
        self._data_queue = []
        self._filtered_data = None

    def warm_reset(self, fill_value: np.ndarray) -> None:
        """Reset and pre-fill queue so filtered output is available immediately."""
        self._data_queue = [fill_value.copy() for _ in range(self._window_size)]
        self._filtered_data = fill_value.copy()

    def add_data(self, new_data: np.ndarray) -> None:
        assert len(new_data) == self._data_size

        if len(self._data_queue) > 0 and np.array_equal(new_data, self._data_queue[-1]):
            return  # skip duplicate data

        if len(self._data_queue) >= self._window_size:
            self._data_queue.pop(0)

        self._data_queue.append(new_data)
        self._filtered_data = self._apply_filter()

    def data_ready(self) -> bool:
        return self._filtered_data is not None

    @property
    def filtered_data(self) -> np.ndarray:
        if self._filtered_data is None:
            raise ValueError("Filtered data is not available yet")
        return self._filtered_data


# ==============================================================
#  One Euro Filter — single scalar channel
# ==============================================================
class OneEuroFilter:
    """One Euro Filter for a single scalar signal.

    Reference: Casiez, Roussel, Vogel (2012)
    """

    def __init__(self, min_cutoff: float = 1.2, beta: float = 0.015, d_cutoff: float = 1.0):
        self._min_cutoff = min_cutoff
        self._beta = beta
        self._d_cutoff = d_cutoff
        self._x_prev: float | None = None
        self._dx_prev: float | None = None
        self._t_prev: float | None = None

    def reset(self) -> None:
        self._x_prev = None
        self._dx_prev = None
        self._t_prev = None

    def _alpha(self, cutoff: float, dt: float) -> float:
        tau = 1.0 / (2.0 * np.pi * cutoff)
        return dt / (dt + tau)

    def filter(self, x: float, t: float) -> float:
        if self._x_prev is None or self._t_prev is None:
            self._x_prev = x
            self._dx_prev = 0.0
            self._t_prev = t
            return x

        dt = t - self._t_prev
        self._t_prev = t

        # Derivative smoothing
        dx = (x - self._x_prev) / dt if dt > 1e-8 else 0.0
        a_d = self._alpha(self._d_cutoff, dt)
        dx = a_d * dx + (1.0 - a_d) * self._dx_prev
        self._dx_prev = dx

        # Adaptive cutoff: increases with signal speed
        cutoff = self._min_cutoff + self._beta * abs(dx)

        # Low-pass filter
        a = self._alpha(cutoff, dt)
        x_filtered = a * x + (1.0 - a) * self._x_prev
        self._x_prev = x_filtered

        return x_filtered


# ==============================================================
#  OneEuroPoseFilter — per-channel One Euro on SE3 poses
# ==============================================================
class OneEuroPoseFilter:
    """Applies One Euro filtering independently to each scalar
    component of a jaxlie.SE3 pose: translation (x,y,z) and
    rotation quaternion (w,x,y,z)."""

    def __init__(self, min_cutoff: float = 1.2, beta: float = 0.015, d_cutoff: float = 1.0):
        self._filters = [OneEuroFilter(min_cutoff, beta, d_cutoff) for _ in range(7)]

    def reset(self) -> None:
        for f in self._filters:
            f.reset()

    def filter(self, pose: jaxlie.SE3, t: float) -> jaxlie.SE3:
        trans = np.array(pose.translation())
        quat = np.array(pose.rotation().wxyz)  # (w, x, y, z)
        components = np.concatenate([trans, quat])  # [tx, ty, tz, qw, qx, qy, qz]

        filtered = np.array([self._filters[i].filter(float(components[i]), t) for i in range(7)])

        # Use jaxlie for correct construction from wxyz
        rotation_filtered = jaxlie.SO3(wxyz=jnp.array(filtered[3:]))
        return jaxlie.SE3.from_rotation_and_translation(
            rotation_filtered, jnp.array(filtered[:3])
        )
