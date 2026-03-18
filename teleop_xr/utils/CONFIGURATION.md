# TeleopXR Anti-Jitter Configuration

This document describes the configuration parameters for reducing jitter and oscillation
during VR teleoperation, inspired by openarmx_teleop_vr_pico's implementation.

## Quick Start

For immediate effect, set these environment variables before running teleop_xr:

```bash
# Recommended configuration for stable teleoperation
export TELEOP_IK_MAX_ITERATIONS=10
export TELEOP_FILTER_WEIGHTS="0.2,0.3,0.5"
export TELEOP_SLOW_MAX_STEP_DEG=1.0
export TELEOP_FAST_MAX_STEP_DEG=8.0
export TELEOP_USE_SMOOTH_LIMITER=1
```

## Environment Variables

### IK Solver Parameters

| Variable | Default | Description |
|----------|---------|-------------|
| `TELEOP_IK_MAX_ITERATIONS` | 10 | Maximum IK solver iterations per cycle. Higher values give more accurate solutions but take longer. |
| `TELEOP_IK_GTOL` | 1e-4 | Gradient tolerance for IK convergence. |
| `TELEOP_IK_FTOL` | 1e-6 | Function value tolerance for IK convergence. |

### Joint Filter Parameters

| Variable | Default | Description |
|----------|---------|-------------|
| `TELEOP_FILTER_WEIGHTS` | "0.2,0.3,0.5" | Weights for weighted moving average filter on joint outputs. Shorter window = lower latency but less smoothing. |

### Joint Step Limiting (Anti-Jitter Core)

| Variable | Default | Description |
|----------|---------|-------------|
| `TELEOP_SLOW_MAX_STEP_DEG` | 1.0 | Maximum joint step in degrees per control cycle in slow/precision mode. |
| `TELEOP_FAST_MAX_STEP_DEG` | 8.0 | Maximum joint step in degrees per control cycle in fast mode. Set to 0 to disable limit. |
| `TELEOP_CONTROL_RATE` | 100.0 | Control loop frequency in Hz. |
| `TELEOP_LIMITER_SOFTNESS` | 0.8 | Softness factor for smooth clamping (0=hard, 1=soft). Higher values give smoother transitions. |
| `TELEOP_USE_SMOOTH_LIMITER` | 1 | Enable smooth joint limiter (1) or use legacy hard clamping (0). |

### Drift and Delta Limits

| Variable | Default | Description |
|----------|---------|-------------|
| `TELEOP_MAX_JOINT_DELTA` | 0.03 | Maximum joint delta in radians (legacy, used when smooth limiter is disabled). |
| `TELEOP_MIN_JOINT_DELTA` | 0.002 | Minimum joint delta threshold for publishing commands. |
| `TELEOP_MAX_DRIFT` | 0.06 | Maximum allowed drift from hardware position in radians. |

### Trajectory Parameters

| Variable | Default | Description |
|----------|---------|-------------|
| `TELEOP_TRAJ_DURATION_MS` | 20 | Trajectory point duration in milliseconds. |

## Speed Modes

The system supports two speed modes, similar to openarmx_teleop_vr_pico:

### Slow Mode (Precision)
- Default mode for fine control
- Limited to `TELEOP_SLOW_MAX_STEP_DEG` per cycle
- At 100Hz with 1.0°/cycle: max 100°/s joint velocity
- Recommended for: precise positioning, delicate operations

### Fast Mode
- Activated by pushing right controller thumbstick up (> 0.5)
- Limited to `TELEOP_FAST_MAX_STEP_DEG` per cycle
- At 100Hz with 8.0°/cycle: max 800°/s joint velocity
- Recommended for: large movements, quick repositioning

## Comparison with openarmx_teleop_vr_pico

| Feature | openarmx_teleop_vr_pico | teleop_xr (after fix) |
|---------|------------------------|----------------------|
| Control rate | 100 Hz (configurable) | Event-driven + 100Hz limiter |
| IK iterations | 3 (configurable) | 10 (configurable) |
| Slow step limit | 1.0°/cycle | 1.0°/cycle |
| Fast step limit | 12.0°/cycle | 8.0°/cycle |
| Speed mode switch | Via rate topic | Via thumbstick |
| Constraint mode | joint/link | Not implemented |

## Tuning Guide

### If robot is still jittery:
1. Reduce `TELEOP_SLOW_MAX_STEP_DEG` (try 0.5)
2. Increase `TELEOP_LIMITER_SOFTNESS` (try 0.9)
3. Use longer filter window: `TELEOP_FILTER_WEIGHTS="0.1,0.15,0.25,0.5"`

### If robot response is too slow:
1. Increase `TELEOP_SLOW_MAX_STEP_DEG` (try 2.0)
2. Use shorter filter window: `TELEOP_FILTER_WEIGHTS="0.4,0.6"`
3. Increase `TELEOP_IK_MAX_ITERATIONS` (try 15)

### If robot makes sudden jumps:
1. Enable smooth limiter: `TELEOP_USE_SMOOTH_LIMITER=1`
2. Reduce `TELEOP_MAX_DRIFT` (try 0.03)
3. Check that deadman switch is working properly

## Example Configurations

### Maximum Stability (for delicate operations)
```bash
export TELEOP_IK_MAX_ITERATIONS=15
export TELEOP_FILTER_WEIGHTS="0.1,0.15,0.25,0.5"
export TELEOP_SLOW_MAX_STEP_DEG=0.5
export TELEOP_FAST_MAX_STEP_DEG=4.0
export TELEOP_LIMITER_SOFTNESS=0.9
export TELEOP_MAX_DRIFT=0.03
```

### Maximum Speed (for large movements)
```bash
export TELEOP_IK_MAX_ITERATIONS=8
export TELEOP_FILTER_WEIGHTS="0.4,0.6"
export TELEOP_SLOW_MAX_STEP_DEG=2.0
export TELEOP_FAST_MAX_STEP_DEG=0  # Disabled
export TELEOP_LIMITER_SOFTNESS=0.5
export TELEOP_MAX_DRIFT=0.1
```

### Balanced (default)
```bash
export TELEOP_IK_MAX_ITERATIONS=10
export TELEOP_FILTER_WEIGHTS="0.2,0.3,0.5"
export TELEOP_SLOW_MAX_STEP_DEG=1.0
export TELEOP_FAST_MAX_STEP_DEG=8.0
export TELEOP_LIMITER_SOFTNESS=0.8
export TELEOP_MAX_DRIFT=0.06
```
