#!/bin/bash
# Record the real robot's camera, lidar, odometry and our lane topics (T10/T11, lab PC).
#
#   tools/record_bag.sh <name>          e.g. tools/record_bag.sh lap_lights_on
#
# Saves ~/autorace_bags/<date>_<name>/. Ctrl-C stops the recording. The camera is recorded
# compressed (~1 MB/s), never the decoded raw image. Replay at home (detection only, live
# tuning with ros2 param set):
#   ros2 bag play ~/autorace_bags/<folder> --loop
#   ros2 launch autorace_lane lane_following.launch.py profile:=real drive:=false
NAME=${1:-run}
OUT=~/autorace_bags/$(date +%Y%m%d_%H%M%S)_$NAME
mkdir -p ~/autorace_bags
echo "recording to $OUT (Ctrl-C to stop)"
ros2 bag record -o "$OUT" \
  /camera/image_raw/compressed /camera/camera_info \
  /scan /odom /tf /tf_static /cmd_vel /joint_states \
  /lane /lane/path /control/state /control/target
