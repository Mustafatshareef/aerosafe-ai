#!/bin/bash
# Stop everything started by run_demo.sh
tmux kill-session -t aerosafe 2>/dev/null
pkill -f mavsdk_server 2>/dev/null
pkill -f perception_node.py 2>/dev/null
pkill -f supervisor_flight.py 2>/dev/null
pkill -x px4 2>/dev/null
pkill -f "gz sim" 2>/dev/null
echo "AeroSafe demo stopped."
