#!/bin/bash
# AeroSafe AI v2 - "playground" scene: people standing ahead of the drone,
# with ONE small free gap (centre about x=15, y=1) that is >= 3 m from everyone.
# Drone starts at (0,0) facing +x.
spawn () {
  gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
    --req "sdf_filename: \"https://fuel.gazebosim.org/1.0/OpenRobotics/models/Casual%20female\", name: \"$1\", pose: {position: {x: $2, y: $3, z: 0}}"
}
# front row
spawn person_1 12 -4
spawn person_2 12 -1.5
spawn person_3 12 3.5
# middle row
spawn person_4 15 -3
spawn person_5 15 5
# back row
spawn person_6 18 -1.5
spawn person_7 18 4
spawn person_8 18 -5
echo "Crowd spawned (8 people). Free gap around x=15, y=1."
