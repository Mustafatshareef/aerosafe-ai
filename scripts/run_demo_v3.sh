#!/bin/bash
# AeroSafe AI - one-command demo launcher (v3: filming orbit + walking players + forced landing) (tmux, 4 panes in one terminal)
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
pkill -f perception_node 2>/dev/null
pkill -f walk_people.py 2>/dev/null
pkill -f "supervisor_flight.py|supervisor_v2.py|supervisor_v3.py" 2>/dev/null
pkill -x px4 2>/dev/null
pkill -f "gz sim" 2>/dev/null
pkill -9 -f "gz sim" 2>/dev/null; while pgrep -f "gz sim" >/dev/null; do sleep 1; done; sleep 2
sleep 3

tmux new-session -d -s $SESSION -x 200 -y 50
tmux set -t $SESSION mouse on
tmux split-window -t $SESSION; tmux select-layout -t $SESSION tiled
tmux split-window -t $SESSION; tmux select-layout -t $SESSION tiled
tmux split-window -t $SESSION; tmux select-layout -t $SESSION tiled

# 0: PX4 (no venv)
tmux send-keys -t $SESSION:0.0 "cd $PX4 && make px4_sitl gz_x500_depth" C-m

# 1: wait for Gazebo, then spawn the person 20 m ahead
tmux send-keys -t $SESSION:0.1 "cd $PROJ && echo 'Waiting for Gazebo...' && $WAIT_GZ && sleep 3 && python3 ./scripts/spawn_playground.py && (python3 ./scripts/walk_people.py > /tmp/aerosafe_walkers.log 2>&1 &) && echo Walkers started" C-m

# 2: perception (venv)
tmux send-keys -t $SESSION:0.2 "cd $PROJ && $VENV && echo 'Waiting for Gazebo...' && $WAIT_GZ && sleep 5 && python perception/perception_node_v3.py" C-m

# 3: supervisor (venv) - starts after perception has loaded
tmux send-keys -t $SESSION:0.3 "cd $PROJ && $VENV && echo 'Waiting for Gazebo...' && $WAIT_GZ && sleep 20 && python -u control/supervisor_v3.py" C-m

tmux select-pane -t $SESSION:0.1
tmux attach -t $SESSION
