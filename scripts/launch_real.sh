#!/bin/bash
# OpenArm VR Teleoperation - Real Hardware Mode (SSH-compatible)
# Launches CAN config + real hardware + teleop_xr, with GUI on the local monitor.
#
# Usage:
#   bash launch_real.sh [right_can] [left_can]
#   bash launch_real.sh --fg [right_can] [left_can]
#   bash launch_real.sh --bg [right_can] [left_can]
#
#   right_can: CAN interface for right arm (default: can0)
#   left_can:  CAN interface for left arm (default: can1)
#
# Reconnect after SSH disconnect:
#   tmux attach -t openarm_real

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION_NAME="openarm_real"

setup_display() {
    if [ -z "$DISPLAY" ]; then
        local x_socket
        x_socket=$(ls /tmp/.X11-unix/ 2>/dev/null | head -1)
        if [ -n "$x_socket" ]; then
            export DISPLAY=":${x_socket#X}"
        else
            export DISPLAY=":0"
        fi
        echo "  DISPLAY not set (SSH session), using $DISPLAY"
    fi

    if [ -z "$XAUTHORITY" ]; then
        local uid
        uid=$(id -u)
        for candidate in \
            "/run/user/${uid}/gdm/Xauthority" \
            "$HOME/.Xauthority" \
            "/run/user/${uid}/.mutter-Xwaylandauth."*; do
            if [ -f "$candidate" ]; then
                export XAUTHORITY="$candidate"
                echo "  XAUTHORITY=$XAUTHORITY"
                break
            fi
        done
    fi

    if [ -z "$DBUS_SESSION_BUS_ADDRESS" ]; then
        local uid
        uid=$(id -u)
        if [ -S "/run/user/${uid}/bus" ]; then
            export DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/${uid}/bus"
        fi
    fi
}

run_teleop_real() {
    local RIGHT_CAN="${1:-can0}"
    local LEFT_CAN="${2:-can1}"

    source /opt/ros/humble/setup.bash
    # TODO: Create ~/ros2_ws with openarm_bringup if missing (see setup below)
    source ~/ros2_ws/install/setup.bash 2>/dev/null || echo "WARNING: ~/ros2_ws not found. Run setup first."

    export PATH="$HOME/.local/bin:$PATH"

    # Set PYTHONPATH for local teleop_xr package and pyroki_clone (no pip install needed)
    TELEOP_XR_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
    PYROKI_SRC="$(cd "$SCRIPT_DIR/../.." && pwd)/pyroki_clone/src"
    export PYTHONPATH="${TELEOP_XR_ROOT}:${PYROKI_SRC}:${PYTHONPATH:-}"

    # Conservative parameters for FIRST real hardware test (safety first!)
    # See docs/REAL_HARDWARE_TESTING.md for tuning
    export TELEOP_IK_MAX_ITERATIONS="${TELEOP_IK_MAX_ITERATIONS:-10}"
    export TELEOP_SLOW_MAX_STEP_DEG="${TELEOP_SLOW_MAX_STEP_DEG:-0.5}"
    export TELEOP_FAST_MAX_STEP_DEG="${TELEOP_FAST_MAX_STEP_DEG:-4.0}"
    export TELEOP_LIMITER_SOFTNESS="${TELEOP_LIMITER_SOFTNESS:-0.9}"
    export TELEOP_MAX_DRIFT="${TELEOP_MAX_DRIFT:-0.12}"
    export TELEOP_USE_SMOOTH_LIMITER="${TELEOP_USE_SMOOTH_LIMITER:-1}"
    export TELEOP_TRAJ_DURATION_MS="${TELEOP_TRAJ_DURATION_MS:-50}"

    setup_display

    SERVER_IP=$(hostname -I 2>/dev/null | awk '{print $1}')

    echo "============================================="
    echo " OpenArm VR Teleop - REAL HARDWARE"
    echo " Host:    ${SERVER_IP:-unknown}"
    echo " Display: $DISPLAY"
    echo " Right arm CAN: $RIGHT_CAN"
    echo " Left arm CAN:  $LEFT_CAN"
    echo "============================================="

    echo ""
    echo "SAFETY CHECK:"
    echo "  - Is the emergency stop accessible?"
    echo "  - Are all motor cables secure?"
    echo "  - Is the workspace clear?"
    read -p "Continue? (y/N) " confirm
    if [[ "$confirm" != "y" && "$confirm" != "Y" ]]; then
        echo "Aborted."
        exit 0
    fi

    echo ""
    echo "[1/3] Configuring CAN-FD interfaces..."
    sudo openarm-can-configure-socketcan "$RIGHT_CAN" -fd || echo "WARNING: Failed to configure $RIGHT_CAN"
    sudo openarm-can-configure-socketcan "$LEFT_CAN" -fd  || echo "WARNING: Failed to configure $LEFT_CAN"
    echo "CAN status:"
    ip -details link show "$RIGHT_CAN" 2>/dev/null | head -3 || true
    ip -details link show "$LEFT_CAN" 2>/dev/null | head -3 || true

    echo "[2/4] Launching OpenArm bimanual with real hardware (forward controller)..."
    ros2 launch openarm_bringup openarm.bimanual.launch.py \
      right_can_interface:="$RIGHT_CAN" \
      left_can_interface:="$LEFT_CAN" \
      robot_controller:=forward_position_controller 2>&1 &
    LAUNCH_PID=$!
    sleep 8

    echo "[3/3] Launching teleop_xr with IK mode (forward position servo)..."
    python3 -m teleop_xr.ros2 \
      --mode ik \
      --robot-class openarm \
      --urdf-topic /robot_description \
      --left-output-topic /left_forward_position_controller/commands \
      --right-output-topic /right_forward_position_controller/commands \
      --left-gripper-topic /left_gripper_controller/gripper_cmd \
      --right-gripper-topic /right_gripper_controller/gripper_cmd 2>&1 &
    TELEOP_PID=$!

    sleep 5
    echo ""
    echo "============================================="
    echo " REAL HARDWARE - Both processes running."
    echo " RViz2 should appear on the remote monitor."
    echo ""
    echo " VR headset URL: https://${SERVER_IP}:4443"
    echo ""
    echo " Hold both grips (deadman) to start control."
    echo " Release grips to stop immediately."
    echo ""
    echo " Reconnect:  tmux attach -t ${SESSION_NAME}"
    echo " Stop:       Ctrl+C or: bash $SCRIPT_DIR/stop_teleop.sh"
    echo "============================================="

    cleanup() {
        # Guard: prevent double execution on repeated SIGINT
        if [ -n "${_CLEANUP_RUN}" ]; then
            return
        fi
        _CLEANUP_RUN=1
        echo ""
        echo "Shutting down REAL HARDWARE..."

        # STEP 1: Kill teleop first (stop sending commands)
        echo "[cleanup] teleop stopping..."
        kill $TELEOP_PID 2>/dev/null || true
        wait $TELEOP_PID 2>/dev/null || true

        # Three-step graceful → forceful fallback
        pkill -INT -f "teleop_xr.ros2" 2>/dev/null || true
        sleep 0.5
        pkill -TERM -f "teleop_xr.ros2" 2>/dev/null || true
        sleep 0.5
        pkill -9 -f "teleop_xr.ros2" 2>/dev/null || true
        echo "[cleanup] teleop stopped"

        # STEP 2: Wait for trajectory topics to drain
        sleep 1

        # STEP 3: Deactivate controllers gracefully
        echo "[cleanup] controllers deactivating..."
        ros2 control switch_controllers --deactivate \
            left_forward_position_controller \
            right_forward_position_controller 2>/dev/null || true
        echo "[cleanup] controllers deactivated"

        # STEP 4: Kill launch process last
        kill $LAUNCH_PID 2>/dev/null || true
        wait $LAUNCH_PID 2>/dev/null || true
        echo "[cleanup] launch stopped"

        # Ensure no background jobs linger (prevents bash wait hang)
        jobs -p | xargs -r kill -9 2>/dev/null || true
        wait 2>/dev/null || true
    }
    trap cleanup INT TERM

    wait $LAUNCH_PID 2>/dev/null || true
}

FG_MODE=false
BG_MODE=false
if [[ "${1:-}" == "--fg" ]]; then
    FG_MODE=true
    shift
elif [[ "${1:-}" == "--bg" ]]; then
    BG_MODE=true
    shift
fi

RIGHT_CAN="${1:-can0}"
LEFT_CAN="${2:-can1}"

if $FG_MODE; then
    run_teleop_real "$RIGHT_CAN" "$LEFT_CAN"
elif $BG_MODE; then
    LOG_FILE="/tmp/openarm_real_$(date +%Y%m%d_%H%M%S).log"
    echo "Starting in background with nohup..."
    echo "NOTE: Safety prompt will be skipped in --bg mode."
    nohup bash "$SCRIPT_DIR/launch_real.sh" --fg "$RIGHT_CAN" "$LEFT_CAN" > "$LOG_FILE" 2>&1 &
    BGPID=$!
    sleep 3
    echo "Background PID: $BGPID"
    echo "Log file: $LOG_FILE"
    echo "  Monitor:  tail -f $LOG_FILE"
    echo "  Stop:     bash $SCRIPT_DIR/stop_teleop.sh"
else
    if command -v tmux &>/dev/null; then
        if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
            echo "Session '$SESSION_NAME' already exists."
            echo "  Attach:  tmux attach -t $SESSION_NAME"
            echo "  Kill:    tmux kill-session -t $SESSION_NAME"
            exit 1
        fi
        echo "Starting in tmux session '$SESSION_NAME'..."
        tmux new-session -d -s "$SESSION_NAME" \
            "bash $SCRIPT_DIR/launch_real.sh --fg $RIGHT_CAN $LEFT_CAN"
        sleep 2
        echo "tmux session '$SESSION_NAME' started."
        echo "  Attach:  tmux attach -t $SESSION_NAME"
        echo "  Kill:    tmux kill-session -t $SESSION_NAME"
    else
        echo "tmux not found. Options:"
        echo "  bash launch_real.sh --fg   # foreground (dies on SSH disconnect)"
        echo "  bash launch_real.sh --bg   # background with nohup"
        echo "  sudo apt install tmux      # install tmux for best experience"
        echo ""
        echo "Running in foreground..."
        run_teleop_real "$RIGHT_CAN" "$LEFT_CAN"
    fi
fi
