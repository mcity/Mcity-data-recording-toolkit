#!/bin/bash

# Lidar + INS recorder (no cameras), for the lidar-to-INS calibration drive
# (figure-8 session). One rosbag2 process is enough here: lidar at 10 Hz plus
# the INS topics at 100 Hz is far below what a single writer can handle, so
# there is no need for the three-way split used when cameras are recorded.
#
#   lidar_ins_tf  -> /rslidar_points, all /ins/* topics below, /tf, /tf_static  (INS reliable)
#
# /tf and /tf_static are kept on purpose: /tf carries the INS pose
# (map -> oxts_link) that the hand-eye solve uses.
#
# The bag is written to <run_name>/lidar_ins_tf, the same name and layout the
# split-cams script uses, so the calibration tools find it in the usual place.
# It keeps the normal chunked mcap profile, so it opens in Foxglove.
#
# Usage: ./record-lidar-ins.sh <run_name>
#
# Creates:
#   <base_dir>/<run_name>/lidar_ins_tf/
#
# Ctrl-C stops the recorder cleanly (SIGINT lets mcap finalize its index).

if [ -z "$1" ]; then
    echo "Usage: $0 <run_name>"
    exit 1
fi

run_name="$1"

# Path to the base directory where the data will be saved, depending on which drive you will be saving to
# SENSOR DRIVE
#base_dir="/media/mcity/SENSOR_DATA_B/june4-2026"
base_dir="/media/mcity/New Volume/nov24-2026/calibration"

# MAIN OS DRIVE
#base_dir="/home/mcity/mcity-engineering/xujie/data-capture/may8-2026"

out_dir="$base_dir/$run_name"

# rosbag2 RAM cache (bounded so it can't OOM).
cache=4000000000

ins_topics=(
  /ins/imu
  /ins/nav_sat_fix
  /ins/nav_sat_ref
  /ins/lever_arm
  /ins/ncom
  /ins/odometry
  /ins/velocity
  /ins/ecef_pos
)

# Record /ins/* reliably -- the OXTS publisher is reliable but rosbag2 otherwise
# subscribes best-effort and drops INS messages under load.
qos_overrides="$(dirname "$0")/ins_reliable_qos.yaml"

if [ ! -f "$qos_overrides" ]; then
    echo "QoS override file not found: $qos_overrides"
    exit 1
fi

# The override only applies to topics listed in the yaml. Warn about any INS
# topic that is missing from it, since that one would be recorded best-effort.
for t in "${ins_topics[@]}"; do
    if ! grep -qE "^[[:space:]]*${t}:" "$qos_overrides"; then
        echo "WARNING: $t has no entry in $(basename "$qos_overrides") -- it will NOT be recorded reliably."
    fi
done

if [ -e "$out_dir/lidar_ins_tf" ]; then
    echo "Output already exists under $out_dir -- pick a new <run_name>."
    exit 1
fi
mkdir -p "$out_dir"

# --- Sensors: lidar + INS + tf ---
ros2 bag record -s mcap \
  --max-cache-size "$cache" \
  --qos-profile-overrides-path "$qos_overrides" \
  /rslidar_points \
  "${ins_topics[@]}" \
  /tf \
  /tf_static \
  -o "$out_dir/lidar_ins_tf" &
s_pid=$!

# Stop the recorder cleanly on Ctrl-C.
trap 'echo; echo "Stopping recorder..."; kill -INT "$s_pid" 2>/dev/null' INT TERM

echo "Recording (Ctrl-C to stop):"
echo "  lidar_ins_tf    -> $out_dir/lidar_ins_tf   (pid $s_pid)"
echo

# Loop so the script keeps waiting while the recorder finalizes after Ctrl-C
# (the first wait returns as soon as the trap fires).
while kill -0 "$s_pid" 2>/dev/null; do
    wait "$s_pid"
done
