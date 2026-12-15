#!/bin/bash
# Spawn the test person 20 m in front of the drone
gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
  --req 'sdf_filename: "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Casual%20female", name: "person_1", pose: {position: {x: 20, y: 0, z: 0}}'
