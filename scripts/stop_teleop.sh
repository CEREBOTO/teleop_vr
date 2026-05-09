#!/bin/bash
# Stop all OpenArm teleop processes and tmux sessions
# Usage: bash stop_teleop.sh

echo "Stopping teleop processes..."

# Kill known tmux sessions
for session in openarm_sim openarm_real openarm_record; do
    if tmux has-session -t "$session" 2>/dev/null; then
        echo "  Killing tmux session: $session"
        tmux kill-session -t "$session"
    fi
done

# Kill any remaining teleop_xr or ros2 launch processes
pkill -f "teleop_xr.ros2" 2>/dev/null && echo "  Killed teleop_xr"
pkill -f "openarm.bimanual.launch" 2>/dev/null && echo "  Killed ros2 launch"
pkill -f "ros2_control_node" 2>/dev/null && echo "  Killed ros2_control_node"

# Wait briefly, then force-kill any survivors (releases GPU memory)
sleep 1
pkill -9 -f "teleop_xr.ros2" 2>/dev/null && echo "  Force-killed teleop_xr"
pkill -9 -f "openarm.bimanual.launch" 2>/dev/null && echo "  Force-killed ros2 launch"

echo "Done."
