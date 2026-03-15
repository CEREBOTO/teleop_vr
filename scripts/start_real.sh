#!/bin/bash
# One-command real hardware startup
# Run this in a terminal where you can type your sudo password:
#   bash ~/workspace/start_real.sh

set -e

RIGHT_CAN=${1:-can0}
LEFT_CAN=${2:-can1}

source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export PATH="$HOME/.local/bin:$HOME/.local/node/bin:$PATH"
export PYTHONPATH="/tmp/pyroki_clone/src:${PYTHONPATH:-}"

# Display setup for SSH
if [ -z "$DISPLAY" ]; then
    x_socket=$(ls /tmp/.X11-unix/ 2>/dev/null | head -1)
    [ -n "$x_socket" ] && export DISPLAY=":${x_socket#X}" || export DISPLAY=":0"
fi
[ -z "$XAUTHORITY" ] && [ -f "/run/user/$(id -u)/gdm/Xauthority" ] && export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"

SERVER_IP=$(hostname -I | awk '{print $1}')

echo "============================================="
echo " OpenArm VR Teleop - REAL HARDWARE"
echo " Host:    ${SERVER_IP}"
echo " Right:   $RIGHT_CAN  |  Left: $LEFT_CAN"
echo "============================================="
echo ""
echo "Configuring CAN-FD (sudo password required)..."
sudo openarm-can-configure-socketcan "$RIGHT_CAN" -fd
sudo openarm-can-configure-socketcan "$LEFT_CAN" -fd

echo ""
echo "CAN status:"
ip -details link show "$RIGHT_CAN" | head -3
ip -details link show "$LEFT_CAN" | head -3

echo ""
echo "Launching OpenArm real hardware..."
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  right_can_interface:="$RIGHT_CAN" \
  left_can_interface:="$LEFT_CAN" 2>&1 &
LAUNCH_PID=$!
sleep 8

echo "Launching teleop_xr..."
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
echo " REAL HARDWARE RUNNING"
echo " VR: https://${SERVER_IP}:4443"
echo " Ctrl+C to stop"
echo "============================================="

trap "echo 'Shutting down...'; kill $TELEOP_PID $LAUNCH_PID 2>/dev/null; wait; echo 'Done.'" INT TERM
wait
