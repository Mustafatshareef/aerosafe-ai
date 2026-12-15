#!/bin/bash
# Simulated critical fault for the v2 demo.
#   ./scripts/emergency.sh          -> FORCED landing: keeps descending, only steers to a safe spot
#   ./scripts/emergency.sh search   -> controlled emergency: hover, look around 360 deg, then land
if [ "$1" == "search" ]; then
  echo emergency > /dev/udp/127.0.0.1/15001; echo "EMERGENCY (search mode) signal sent."
else
  echo forced > /dev/udp/127.0.0.1/15001; echo "FORCED LANDING signal sent."
fi
