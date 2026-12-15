#!/bin/bash
# Usage: ./scripts/move_person.sh X Y
#   ./scripts/move_person.sh 20 15   -> move out of the drone's path
#   ./scripts/move_person.sh 20 0    -> back in front of the drone
X=${1:-20}
Y=${2:-15}
gz service -s /world/default/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req "name: \"person_1\", position: {x: $X, y: $Y, z: 0}"
