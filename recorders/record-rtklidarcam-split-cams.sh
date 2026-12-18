#!/bin/bash

# Split recorder: records as THREE rosbag2 processes so the writer CPU is spread
# across cores. A single writer saturates a core around 30 Hz (~160% CPU,
# dropping frames); splitting keeps each writer well under one core so nothing
# drops.
#
#   camA          -> cam1,cam2,cam3  (image_raw + camera_info)
#   camB          -> cam4,cam5,cam6  (image_raw + camera_info)
#   lidar_ins_tf  -> /rslidar_points, all /ins/* topics below, /tf, /tf_static  (INS reliable)
#
# The two camera groups are balanced equally (3 each, no extra topics) and the
# sensors get their own process -- an earlier 2-way split lost frames on the group
# that also carried the sensors, because that writer was heavier than the other.
#
# All three bags keep the normal chunked mcap profile, so each opens in Foxglove
# (unlike --storage-preset-profile fastwrite, which drops the chunk index). Merge
# them with merge-split-cams.sh for a single combined bag.
#
# The camera driver does not publish exposure, so the recorder also saves every
# camera node's parameters (exposure_time, gamma, ...) as they are at record
# start to <run_name>/camera_params.yaml. That file is the record of the
# exposure the session was shot with.
#
# Usage: ./record-rtklidarcam-split-cams.sh <run_name>
#
# Creates:
#   <base_dir>/<run_name>/camA/
#   <base_dir>/<run_name>/camB/
#   <base_dir>/<run_name>/lidar_ins_tf/
#   <base_dir>/<run_name>/camera_params.yaml
#   <base_dir>/<run_name>/camera_settings/   (each camera's full settings and driver log)
#
# Ctrl-C stops all three recorders cleanly (SIGINT lets mcap finalize its index).
# The script only returns once all three have finished writing.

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
#base_dir="/home/mcity/mcity-engineering/vincebel/data-capture/dec18-2026"

out_dir="$base_dir/$run_name"

# rosbag2 RAM cache per recorder (bounded so it can't OOM).
cam_cache=4000000000

# INS topics. Same list as record-lidar-ins.sh, so a full session can also be
# used for the lidar-to-INS solve.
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
# subscribes best-effort and drops INS messages under load. (lidar_ins_tf carries INS.)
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

if [ -e "$out_dir/camA" ] || [ -e "$out_dir/camB" ] || [ -e "$out_dir/lidar_ins_tf" ]; then
    echo "Output already exists under $out_dir -- pick a new <run_name>."
    exit 1
fi
mkdir -p "$out_dir"

# --- Group A: cam1-3 ---
ros2 bag record -s mcap \
  --max-cache-size "$cam_cache" \
  /arenacam1/image_raw \
  /arenacam1/camera_info \
  /arenacam2/image_raw \
  /arenacam2/camera_info \
  /arenacam3/image_raw \
  /arenacam3/camera_info \
  -o "$out_dir/camA" &
a_pid=$!

# --- Group B: cam4-6 ---
ros2 bag record -s mcap \
  --max-cache-size "$cam_cache" \
  /arenacam4/image_raw \
  /arenacam4/camera_info \
  /arenacam5/image_raw \
  /arenacam5/camera_info \
  /arenacam6/image_raw \
  /arenacam6/camera_info \
  -o "$out_dir/camB" &
b_pid=$!

# --- Sensors: lidar + INS + tf ---
ros2 bag record -s mcap \
  --max-cache-size "$cam_cache" \
  --qos-profile-overrides-path "$qos_overrides" \
  /rslidar_points \
  "${ins_topics[@]}" \
  /tf \
  /tf_static \
  -o "$out_dir/lidar_ins_tf" &
s_pid=$!

# Stop all three recorders cleanly on Ctrl-C.
trap 'echo; echo "Stopping recorders..."; kill -INT "$a_pid" "$b_pid" "$s_pid" 2>/dev/null' INT TERM

echo "Recording (Ctrl-C to stop all):"
echo "  camA (cam1-3)   -> $out_dir/camA           (pid $a_pid)"
echo "  camB (cam4-6)   -> $out_dir/camB           (pid $b_pid)"
echo "  lidar_ins_tf    -> $out_dir/lidar_ins_tf   (pid $s_pid)"
echo

# --- Camera settings snapshot (runs alongside the recorders, does not delay them) ---
params_file="$out_dir/camera_params.yaml"
(
    echo "# Camera node parameters at record start: $(date -Iseconds)"
    echo "# run: $run_name"
    for n in 1 2 3 4 5 6; do
        echo
        echo "# ---- /arenacam$n ----"
        timeout 15 ros2 param dump "/arenacam$n" 2>&1 || echo "# could not read parameters of /arenacam$n"
    done
) > "$params_file"
if grep -q "exposure_time" "$params_file"; then
    echo "Camera settings saved to $params_file:"
    grep -E "^# ---- |exposure_time" "$params_file" | sed 's/^/  /'
else
    echo "WARNING: no exposure_time found in $params_file -- the exposure for this session is NOT logged."
fi
echo

# --- Full camera settings, written by each driver at launch (feature_file) ---
# Newest file per camera from the last 12 h, so a camera relaunched on its
# own still contributes the file of its latest launch.
settings_dir="$out_dir/camera_settings"
mkdir -p "$settings_dir"
newest() { find "$HOME/cam_logs" -name "$1" -mmin -720 -printf '%T@ %p\n' 2>/dev/null | sort -nr | head -1 | cut -d' ' -f2-; }
for n in 1 2 3 4 5 6; do
    f=$(newest "cam${n}_features.txt")
    if [ -n "$f" ]; then
        cp -p "$f" "$settings_dir/arenacam${n}_features.txt"
        echo "  arenacam$n settings: $f"
    else
        echo "WARNING: no settings file for arenacam$n from the last 12 h -- its full settings are NOT saved."
    fi
done
echo

# Loop so the script keeps waiting while the recorders finalize after Ctrl-C
# (a plain wait returns as soon as the trap fires).
while kill -0 "$a_pid" 2>/dev/null || kill -0 "$b_pid" 2>/dev/null || kill -0 "$s_pid" 2>/dev/null; do
    wait "$a_pid" "$b_pid" "$s_pid"
done
echo "All recorders finished."

# Each camera's driver log for the whole session (firmware, PTP status,
# exposure read-backs, warnings), next to its settings file.
for n in 1 2 3 4 5 6; do
    f=$(newest "cam${n}.log")
    [ -n "$f" ] && cp -p "$f" "$settings_dir/arenacam${n}.log"
done
echo "Camera settings and driver logs: $settings_dir"
