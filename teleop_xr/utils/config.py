"""
Configuration management for teleop_xr.

Centralized configuration with validation and type checking.
"""

import os
from dataclasses import dataclass
from typing import List, Optional
import numpy as np


@dataclass
class IKConfig:
    """IK solver configuration parameters."""
    
    # IK solver parameters
    ik_max_iterations: int = 10
    ik_gtol: float = 1e-4
    ik_ftol: float = 1e-6
    
    # Filter parameters
    filter_weights: List[float] = None
    
    # Joint limiting parameters
    slow_max_step_deg: float = 1.0
    fast_max_step_deg: float = 8.0
    control_rate: float = 100.0
    limiter_softness: float = 0.8
    use_smooth_limiter: bool = True
    
    # Legacy parameters
    max_joint_delta: float = 0.03
    min_joint_delta: float = 0.002
    max_drift: float = 0.06
    traj_duration_ms: float = 20.0
    
    def __post_init__(self):
        """Validate parameters after initialization."""
        if self.filter_weights is None:
            self.filter_weights = [0.2, 0.3, 0.5]
        
        self._validate_parameters()
    
    def _validate_parameters(self) -> None:
        """Validate all configuration parameters."""
        # IK parameters
        if not 1 <= self.ik_max_iterations <= 50:
            raise ValueError(f"ik_max_iterations must be between 1-50, got {self.ik_max_iterations}")
        
        if self.ik_gtol <= 0:
            raise ValueError(f"ik_gtol must be positive, got {self.ik_gtol}")
        
        if self.ik_ftol <= 0:
            raise ValueError(f"ik_ftol must be positive, got {self.ik_ftol}")
        
        # Filter weights
        if not self.filter_weights or not all(0 <= w <= 1 for w in self.filter_weights):
            raise ValueError(f"filter_weights must be list of values between 0-1, got {self.filter_weights}")
        
        if abs(sum(self.filter_weights) - 1.0) > 1e-6:
            raise ValueError(f"filter_weights must sum to 1.0, got sum={sum(self.filter_weights)}")
        
        # Joint limiting
        if self.slow_max_step_deg <= 0:
            raise ValueError(f"slow_max_step_deg must be positive, got {self.slow_max_step_deg}")
        
        if self.fast_max_step_deg < 0:
            raise ValueError(f"fast_max_step_deg must be non-negative, got {self.fast_max_step_deg}")
        
        if self.control_rate <= 0:
            raise ValueError(f"control_rate must be positive, got {self.control_rate}")
        
        if not 0 <= self.limiter_softness <= 1:
            raise ValueError(f"limiter_softness must be between 0-1, got {self.limiter_softness}")
        
        # Legacy parameters
        if self.max_joint_delta <= 0:
            raise ValueError(f"max_joint_delta must be positive, got {self.max_joint_delta}")
        
        if self.min_joint_delta <= 0:
            raise ValueError(f"min_joint_delta must be positive, got {self.min_joint_delta}")
        
        if self.max_drift <= 0:
            raise ValueError(f"max_drift must be positive, got {self.max_drift}")
        
        if self.traj_duration_ms <= 0:
            raise ValueError(f"traj_duration_ms must be positive, got {self.traj_duration_ms}")
    
    @classmethod
    def from_env(cls) -> "IKConfig":
        """Create configuration from environment variables."""
        return cls(
            # IK solver
            ik_max_iterations=int(os.environ.get("TELEOP_IK_MAX_ITERATIONS", "10")),
            ik_gtol=float(os.environ.get("TELEOP_IK_GTOL", "1e-4")),
            ik_ftol=float(os.environ.get("TELEOP_IK_FTOL", "1e-6")),
            
            # Filter
            filter_weights=[
                float(w) for w in os.environ.get(
                    "TELEOP_FILTER_WEIGHTS", "0.2,0.3,0.5"
                ).split(",")
            ],
            
            # Joint limiting
            slow_max_step_deg=float(os.environ.get("TELEOP_SLOW_MAX_STEP_DEG", "1.0")),
            fast_max_step_deg=float(os.environ.get("TELEOP_FAST_MAX_STEP_DEG", "8.0")),
            control_rate=float(os.environ.get("TELEOP_CONTROL_RATE", "100.0")),
            limiter_softness=float(os.environ.get("TELEOP_LIMITER_SOFTNESS", "0.8")),
            use_smooth_limiter=os.environ.get("TELEOP_USE_SMOOTH_LIMITER", "1") == "1",
            
            # Legacy
            max_joint_delta=float(os.environ.get("TELEOP_MAX_JOINT_DELTA", "0.03")),
            min_joint_delta=float(os.environ.get("TELEOP_MIN_JOINT_DELTA", "0.002")),
            max_drift=float(os.environ.get("TELEOP_MAX_DRIFT", "0.06")),
            traj_duration_ms=float(os.environ.get("TELEOP_TRAJ_DURATION_MS", "20")),
        )


# Global configuration instance
CONFIG: Optional[IKConfig] = None


def get_config() -> IKConfig:
    """Get the global configuration instance, creating it if needed."""
    global CONFIG
    if CONFIG is None:
        CONFIG = IKConfig.from_env()
    return CONFIG


def reload_config() -> IKConfig:
    """Reload configuration from environment variables."""
    global CONFIG
    CONFIG = IKConfig.from_env()
    return CONFIG
