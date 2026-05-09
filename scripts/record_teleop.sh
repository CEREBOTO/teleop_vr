#!/bin/bash
# Record OpenArm teleop session data via ros2 bag (SSH-compatible)
# Usage:
#   bash record_teleop.sh [output_dir]
#   bash record_teleop.sh --fg [output_dir]
#
# Reconnect: tmux attach -t openarm_record

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION_NAME="openarm_record"

run_record() {
    local OUTPUT="${1:-teleop_recording_$(date +%Y%m%d_%H%M%S)}"

    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash

    echo "Recording to: $OUTPUT"
    echo "Topics:"
    echo "  /joint_states"
    echo "  /left_joint_trajectory_controller/joint_trajectory"
    echo "  /right_joint_trajectory_controller/joint_trajectory"
    echo ""
    echo "Press Ctrl+C to stop recording."

    ros2 bag record \
      /joint_states \
      /left_joint_trajectory_controller/joint_trajectory \
      /right_joint_trajectory_controller/joint_trajectory \
      -o "$OUTPUT"
}

FG_MODE=false
if [[ "${1:-}" == "--fg" ]]; then
    FG_MODE=true
    shift
fi

OUTPUT="${1:-teleop_recording_$(date +%Y%m%d_%H%M%S)}"

if $FG_MODE; then
    run_record "$OUTPUT"
else
    if command -v tmux &>/dev/null; then
        if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
            echo "Session '$SESSION_NAME' already running."
            echo "  Attach:  tmux attach -t $SESSION_NAME"
            echo "  Kill:    tmux kill-session -t $SESSION_NAME"
            exit 1
        fi
        echo "Starting recording in tmux session '$SESSION_NAME'..."
        tmux new-session -d -s "$SESSION_NAME" "bash $SCRIPT_DIR/record_teleop.sh --fg $OUTPUT"
        sleep 1
        echo "  Attach:  tmux attach -t $SESSION_NAME"
    else
        run_record "$OUTPUT"
    fi
fi
