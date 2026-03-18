#!/bin/bash
# Quick launcher for real hardware - delegates to launch_real.sh
#
# Usage:
#   bash start_real.sh              # tmux session (recommended)
#   bash start_real.sh can0 can1    # specify CAN interfaces
#   bash start_real.sh --fg         # foreground mode
#
# For full options see: bash launch_real.sh --help

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$SCRIPT_DIR/launch_real.sh" "$@"
