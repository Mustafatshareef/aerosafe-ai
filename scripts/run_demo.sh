#!/bin/bash
# AeroSafe AI - one-command demo launcher (tmux, 4 panes in one terminal)
#   pane 0: PX4 + Gazebo          pane 1: spawn person / commands
#   pane 2: perception (YOLO)     pane 3: supervisor (flight)

SESSION=aerosafe
PROJ=~/aerosafe-ai
PX4=~/PX4-Autopilot
VENV="source $PROJ/.venv/bin/activate"
WAIT_GZ='until gz topic -l 2>/dev/null | grep -q depth_camera; do sleep 2; done'

# clean old runs (old Gazebo/PX4 left running = two drones in one world)
tmux kill-session -t $SESSION 2>/dev/null
pkill -f mavsdk_server 2>/dev/null
pkill -f perception_node.py 2>/dev/null
pkill -f supervisor_flight.py 2>/dev/null
pkill -x px4 2>/dev/null
pkill -f "gz sim" 2>/dev/null
sleep 3

tmux new-session -d -s $SESSION -x 200 -y 50
tmux set -t $SESSION mouse on
tmux split-window -t $SESSION; tmux select-layout -t $SESSION tiled
tmux split-window -t $SESSION; tmux select-layout -t $SESSION tiled
tmux split-window -t $SESSION; tmux select-layout -t $SESSION tiled

# 0: PX4 (no venv)
tmux send-keys -t $SESSION:0.0 "cd $PX4 && make px4_sitl gz_x500_depth" C-m

# 1: wait for Gazebo, then spawn the person 20 m ahead
tmux send-keys -t $SESSION:0.1 "cd $PROJ && echo 'Waiting for Gazebo...' && $WAIT_GZ && sleep 3 && ./scripts/spawn_person.sh" C-m

# 2: perception (venv)
tmux send-keys -t $SESSION:0.2 "cd $PROJ && $VENV && echo 'Waiting for Gazebo...' && $WAIT_GZ && sleep 5 && python perception/perception_node.py" C-m

# 3: supervisor (venv) - starts after perception has loaded
tmux send-keys -t $SESSION:0.3 "cd $PROJ && $VENV && echo 'Waiting for Gazebo...' && $WAIT_GZ && sleep 20 && python -u control/supervisor_flight.py" C-m

tmux select-pane -t $SESSION:0.1
tmux attach -t $SESSION
