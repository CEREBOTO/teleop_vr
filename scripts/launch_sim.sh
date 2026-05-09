#!/bin/bash
# OpenArm VR Teleoperation - Simulation Mode (SSH-compatible)
# Launches fake hardware + teleop_xr, with GUI on the local monitor.
#
# Usage:
#   bash launch_sim.sh          # tmux session (if available), or foreground
#   bash launch_sim.sh --fg     # run in foreground directly
#   bash launch_sim.sh --bg     # nohup background (survives SSH disconnect)
#
# Reconnect after SSH disconnect:
#   tmux attach -t openarm_sim

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION_NAME="openarm_sim"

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

run_teleop() {
    source /opt/ros/humble/setup.bash
    # TODO: Create ~/ros2_ws with openarm_bringup if missing (see setup below)
    source ~/ros2_ws/install/setup.bash 2>/dev/null || echo "WARNING: ~/ros2_ws not found. Run setup first."

    export PATH="$HOME/.local/bin:$PATH"

    # Set PYTHONPATH for local teleop_xr package and pyroki_clone (no pip install needed)
    TELEOP_XR_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
    PYROKI_SRC="$(cd "$SCRIPT_DIR/../.." && pwd)/pyroki_clone/src"
    export PYTHONPATH="${TELEOP_XR_ROOT}:${PYROKI_SRC}:${PYTHONPATH:-}"

    setup_display

    SERVER_IP=$(hostname -I 2>/dev/null | awk '{print $1}')

    echo "============================================="
    echo " OpenArm VR Teleop - Simulation (Fake HW)"
    echo " Host:    ${SERVER_IP:-unknown}"
    echo " Display: $DISPLAY"
    echo "============================================="

    echo "[1/2] Launching OpenArm bimanual with fake hardware..."
    ros2 launch openarm_bringup openarm.bimanual.launch.py use_fake_hardware:=true 2>&1 &
    LAUNCH_PID=$!
    sleep 8

    echo "[2/2] Launching teleop_xr with IK mode..."
    python3 -m teleop_xr.ros2 \
      --mode ik \
      --robot-class openarm \
      --urdf-topic /robot_description \
      --left-output-topic /left_joint_trajectory_controller/joint_trajectory \
      --right-output-topic /right_joint_trajectory_controller/joint_trajectory \
      --left-gripper-topic /left_gripper_controller/gripper_cmd \
      --right-gripper-topic /right_gripper_controller/gripper_cmd 2>&1 &
    TELEOP_PID=$!

    sleep 5
    echo ""
    echo "============================================="
    echo " Both processes running."
    echo " RViz2 should appear on the remote monitor."
    echo ""
    echo " VR headset URL: https://${SERVER_IP}:4443"
    echo ""
    echo " Reconnect:  tmux attach -t ${SESSION_NAME}"
    echo " Stop:       Ctrl+C or: bash $SCRIPT_DIR/stop_teleop.sh"
    echo "============================================="

    cleanup() {
        echo ""
        echo "Shutting down..."
        kill $TELEOP_PID 2>/dev/null
        kill $LAUNCH_PID 2>/dev/null
        wait $TELEOP_PID 2>/dev/null
        wait $LAUNCH_PID 2>/dev/null
        echo "Done."
    }
    trap cleanup INT TERM

    wait
}

case "${1:-}" in
    --fg)
        run_teleop
        ;;
    --bg)
        LOG_FILE="/tmp/openarm_sim_$(date +%Y%m%d_%H%M%S).log"
        echo "Starting in background with nohup..."
        nohup bash "$SCRIPT_DIR/launch_sim.sh" --fg > "$LOG_FILE" 2>&1 &
        BGPID=$!
        sleep 3
        echo "Background PID: $BGPID"
        echo "Log file: $LOG_FILE"
        echo "  Monitor:  tail -f $LOG_FILE"
        echo "  Stop:     bash $SCRIPT_DIR/stop_teleop.sh"
        ;;
    *)
        if command -v tmux &>/dev/null; then
            if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
                echo "Session '$SESSION_NAME' already exists."
                echo "  Attach:  tmux attach -t $SESSION_NAME"
                echo "  Kill:    tmux kill-session -t $SESSION_NAME"
                exit 1
            fi
            echo "Starting in tmux session '$SESSION_NAME'..."
            tmux new-session -d -s "$SESSION_NAME" "bash $SCRIPT_DIR/launch_sim.sh --fg"
            sleep 2
            echo "tmux session '$SESSION_NAME' started."
            echo "  Attach:  tmux attach -t $SESSION_NAME"
            echo "  Kill:    tmux kill-session -t $SESSION_NAME"
        else
            echo "tmux not found. Options:"
            echo "  bash launch_sim.sh --fg   # foreground (dies on SSH disconnect)"
            echo "  bash launch_sim.sh --bg   # background with nohup (survives SSH disconnect)"
            echo "  sudo apt install tmux     # install tmux for best experience"
            echo ""
            echo "Running in foreground..."
            run_teleop
        fi
        ;;
esac
