#!/bin/bash
# Lane tracking benchmark (lane following optimisation): one command, one row of numbers.
#
#   tools/lane_bench.sh <label> [lane_following.launch.py args, e.g. v_max:=0.15]
#
# Lanes-only world (missions:=none), lab camera model (pi_cam_rect), headless. Three parts:
#   det  detection: 100 random lane poses (seed 1, offset sigma 3 cm, heading 10 deg), the
#        detected centre path against the true centreline (lane_benchmark)
#   B    closed loop from B (after the intersection) to the end of the lines, 180 s
#   A    closed loop from the start line through the S-curve, 45 s (no intersection mission)
# Results in results/lane_bench/: <label>_* files and one line per run in history.csv.
# Never run two simulations at once.
LABEL=$1; shift
WS=~/autorace_ws
OUT=$WS/results/lane_bench
mkdir -p $OUT
cd $WS && source /opt/ros/jazzy/setup.bash && source ~/turtlebot3_ws/install/setup.bash \
  && source install/setup.bash
export ROS_DOMAIN_ID=82 GZ_PARTITION=lanebench

stop_all() {
  ps -eo pid,args | grep -E "gz sim|parameter_bridge|image_bridge|robot_state_publisher|static_transform|ros2 launch|lane_detector|lane_follower|mission_world" \
    | grep -v grep | awk '{print $1}' | xargs -r kill -INT; sleep 5
  ps -eo pid,args | grep -E "gz sim|bridge|state_pub|static_transform|lane_detector|lane_follower|mission_world" \
    | grep -v grep | awk '{print $1}' | xargs -r kill -9; sleep 1
}

sim() {   # sim <log> <pose args...>
  local log=$1; shift
  ros2 launch autorace_sim autorace_sim.launch.py gui:=false camera:=pi_cam_rect missions:=none \
    "$@" > $OUT/${LABEL}_$log.log 2>&1 &
  sleep 12
}

drive() {   # drive <part> <seconds> <pose args...>
  local part=$1 dur=$2; shift 2
  sim sim_$part "$@"
  ros2 launch autorace_lane lane_following.launch.py viewer:=false $LANE_ARGS \
    > $OUT/${LABEL}_${part}_lane.log 2>&1 &
  timeout $((dur * 3 + 60)) ros2 run autorace_lane lane_monitor --ros-args -p duration:=$dur.0 \
    -p label:=${LABEL}_$part -p output:=$OUT > /dev/null 2>&1
  stop_all
}

LANE_ARGS="$*"
stop_all
# detection (SKIP_DET=1: closed loop only, e.g. when only control parameters change)
if [ -z "$SKIP_DET" ]; then
sim sim_det
ros2 launch autorace_lane lane_following.launch.py viewer:=false drive:=false $LANE_ARGS \
  > $OUT/${LABEL}_det_lane.log 2>&1 &
timeout 900 ros2 run autorace_lane lane_benchmark --ros-args -p poses:=100 -p seed:=1 \
  -p label:=${LABEL}_det -p output:=$OUT > /dev/null 2>&1
stop_all
fi
# closed loop
drive B 180 x:=0.258 y:=-0.544 yaw:=1.783
drive A 45 x:=0.8 y:=-1.747 yaw:=0.0

python3 - "$OUT" "$LABEL" "$LANE_ARGS" <<'EOF'
import csv, json, os, sys, time
out, label, args = sys.argv[1:]
def load(name):
    try:
        return json.load(open(os.path.join(out, f'{label}_{name}_summary.json')))
    except (OSError, ValueError):
        return {}
d, b, a = load('det'), load('B'), load('A')
r = lambda v, n=1: None if v is None else round(v, n)
row = {
    'date': time.strftime('%Y-%m-%d %H:%M'), 'label': label, 'args': args,
    'found_pct': r(d.get('lane_found_pct')), 'within_5cm_15deg_pct': r(d.get('within_5cm_15deg_pct')),
    'wrong_lane_pct': r(d.get('wrong_lane_pct')), 'path_err_median_cm': r(d.get('centre_error_median_cm'), 2),
    'dir_err_median_deg': r(d.get('direction_error_median_deg')),
    'B_m': b.get('distance_m'), 'B_s': b.get('duration_s'), 'B_crossings': b.get('line_crossings'),
    'B_rms_cm': b.get('cross_track_rms_cm'), 'B_clear_cm': b.get('min_line_clearance_cm'),
    'B_speed': b.get('mean_speed_mps'), 'B_end': b.get('ended_by'),
    'A_m': a.get('distance_m'), 'A_crossings': a.get('line_crossings'), 'A_rms_cm': a.get('cross_track_rms_cm'),
    'A_clear_cm': a.get('min_line_clearance_cm'),
}
path = os.path.join(out, 'history.csv')
new = not os.path.exists(path)
with open(path, 'a', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(row))
    if new:
        w.writeheader()
    w.writerow(row)
json.dump(row, open(os.path.join(out, f'{label}_bench.json'), 'w'), indent=2)
for k, v in row.items():
    print(f'{k:24s} {v}')
EOF
