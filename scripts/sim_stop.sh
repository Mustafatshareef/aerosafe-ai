#!/bin/bash
# AeroSafe AI - stop every PX4 SITL / Gazebo / mavsdk_server process (simulation only).
# Patterns are anchored to the start of the command line: an unanchored
# 'pkill -f "gz sim"' also kills any shell whose command text contains "gz sim".
pkill -x px4 2>/dev/null
pkill -f '^gz sim' 2>/dev/null
pkill -f '^ruby .*gz sim' 2>/dev/null
pkill -f '^[^ ]*mavsdk_server' 2>/dev/null
pkill -f '^sleep infinity$' 2>/dev/null
sleep 1
pgrep -x px4 >/dev/null && pkill -9 -x px4
pgrep -f '^gz sim' >/dev/null && pkill -9 -f '^gz sim'
pgrep -f '^ruby .*gz sim' >/dev/null && pkill -9 -f '^ruby .*gz sim'
exit 0
