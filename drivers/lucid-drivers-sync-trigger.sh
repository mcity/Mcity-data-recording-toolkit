#!/bin/bash

# ROS2 Camera drivers for LUCID cameras - PTP + Scheduled Action Command sync.
#
# Launches all six cameras with trigger_mode=true, which (in this driver) means
# synchronized capture via PTP + scheduled GigE Vision action commands. Exactly
# ONE camera (cam1) is the action master: it owns the /trigger_all service and
# broadcasts the scheduled action command that fires every camera at the same
# instant in the OXTS RTK GPS timebase.
#
# Fire a synchronized shot with ./trigger-all.sh (or a steady rate with
# ./trigger-all-rate.sh / the action_trigger_rate config below).
#
# Each camera also publishes /arenacamN/camera_info (same header/QoS as its
# images), with intrinsics loaded from camera_intrinsics/intrinsics_matlab-camN.json.
#
# NOTE: this SUPERSEDES lucid-drivers-autoexposure-trigger-mode.sh. With the
# updated driver, trigger_mode=true performs action-command sync (not software
# trigger), so that older script would configure the cameras but never fire.
# Documentation: arena_camera_node/SYNC_TRIGGERING.md

##### CONFIG #####
# bayer_bggr8 matches a 180-deg flip (reverse_x + reverse_y) of the RGGB sensor.
# With NO flip, use bayer_rggb8. See SYNC_TRIGGERING.md (Bayer caveat).
pixelformat="bayer_bggr8" # original
#pixelformat="bayer_rggb8" # no-flip default, faster
#pixelformat="rgb8"
#pixelformat="bayer_rggb16"

gamma=0.5

# Fixed exposure (microseconds) is recommended for deterministic synchronized
# capture under triggering. [verify] tune this for the rig/scene on the vehicle.
# NOTE: must be a FLOAT (e.g. 4000.0). The driver declares exposure_time as a
# double, so rclcpp rejects an integer override like 4000.
#exposure_time=4000.0
#gamma=0.5
target_brightness=70

# Image flip in the camera (same as the ReverseX/ReverseY toggles in ArenaView).
# Set true to mirror. NOTE: flipping a Bayer image changes the effective Bayer
# pattern -- if colors look wrong after flipping, see SYNC_TRIGGERING.md.
reverse_x=true
reverse_y=true


# Shared action keys/mask -- MUST be identical on all six cameras and on the
# fire command. Defaults match the driver defaults.
action_device_key=1
action_group_key=1
action_group_mask=1

# Margin (seconds) added ahead of the scheduled execute time to clear worst-case
# network latency/jitter.
action_lead_time=0.05

# PTP domain. Cameras commonly assume 0; must match RTK grandmaster + switch.
ptp_domain=0

# In-driver continuous rate (Hz) on the master. Defaults to 10 Hz so a fresh
# launch self-fires (needed for continuous recording). Set to 0.0 for one-shot
# only, then fire manually with ./trigger-all.sh.
#action_trigger_rate=10.0
action_trigger_rate=30.0

# Publisher QoS. For RECORDING, reliable avoids silently dropping frames when
# the six synchronized images burst into the recorder at once (best_effort
# discards on buffer overflow; reliable retransmits). keep_last + a few seconds
# of depth absorbs transient stalls without unbounded memory growth. Set
# qos_reliability=best_effort for low-latency live viewing if you are not
# recording.
qos_reliability=reliable
qos_history=keep_last
qos_history_depth=30

# --- Transmission staggering (helps HIGH-RATE recording; does NOT affect sync) ---
# Each camera delays transmitting its already-captured frame by
# (camera_index-1) * scftd_step, so the six synchronized frames arrive at the
# host spread out instead of all at once (which overflows DDS receive buffers at
# 30 Hz). This shapes TRANSMISSION only -- the PTP capture timestamp
# (header.stamp) and the ~us cross-camera sync are unchanged.
#
# Units are device ticks; [verify] on your SDK (LUCID Arena is typically
# nanoseconds). Constraint: keep (5 * scftd_step) + one-frame transmission time
# BELOW the trigger period (1/rate). At 30 Hz the period is ~33 ms; with ~6 ms
# frames, ~4 ms steps put cam6 at 20 ms and finishing ~26 ms -- inside 33 ms.
# Set scftd_step=0 to disable staggering. Tune down if you see frames dropped at
# the cameras (buffer overrun) or up if the host still sees bursty arrival.
scftd_step=4000000        # per-camera frame-transmission-delay step (ns); 0 = off
gev_scpd=0                # inter-packet delay (ns); 0 = off. Raise to throttle each camera's burst.

# Camera intrinsics (camera_info). Resolved to an ABSOLUTE path from this
# script's location (not the current directory), since each camera runs in its
# own gnome-terminal tab. Override with INTRINSICS_DIR=/path/to/dir.
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
intrinsics_dir="${INTRINSICS_DIR:-$script_dir/../camera_intrinsics}"
intrinsics_dir="$(cd "$intrinsics_dir" 2>/dev/null && pwd)" || {
    echo "ERROR: intrinsics directory not found: ${INTRINSICS_DIR:-$script_dir/../camera_intrinsics}" >&2
    exit 1
}

##################

# Every camera's intrinsics file must exist before any tab is launched (the
# driver fails at startup on a missing/invalid file).
missing=()
for n in 1 2 3 4 5 6; do
    [ -f "$intrinsics_dir/intrinsics_matlab-cam$n.json" ] || missing+=("$intrinsics_dir/intrinsics_matlab-cam$n.json")
done
if [ ${#missing[@]} -gt 0 ]; then
    echo "ERROR: missing camera intrinsics file(s):" >&2
    printf '  %s\n' "${missing[@]}" >&2
    exit 1
fi

# Common args for every camera (trigger_mode on -> synchronized action capture).
common_args="-p pixelformat:=$pixelformat -p gamma:=$gamma -p target_brightness:=$target_brightness \
-p reverse_x:=$reverse_x -p reverse_y:=$reverse_y \
-p trigger_mode:=true \
-p action_device_key:=$action_device_key -p action_group_key:=$action_group_key \
-p action_group_mask:=$action_group_mask -p action_lead_time:=$action_lead_time \
-p ptp_domain:=$ptp_domain \
-p qos_reliability:=$qos_reliability -p qos_history:=$qos_history -p qos_history_depth:=$qos_history_depth \
-p gev_scpd:=$gev_scpd"

# NOTE on node naming: the stock node name is hardcoded ("arena_camera_node"),
# so all six would share the same /<node>/trigger_image service and collide.
# We remap each node name with -r __node:=arenacamN. The absolute /trigger_all
# service is created only on the master, so it never collides.

# Camera 1  -- ACTION MASTER (fires /trigger_all; broadcasts the action command)
serial="254300057"
gnome-terminal --tab --title=cam1 -- bash -c "ros2 run arena_camera_node start --ros-args -r __node:=arenacam1 $common_args -p serial:=$serial -p topic:=/arenacam1/image_raw -p camera_name:=arenacam1 -p camera_intrinsics_file:='$intrinsics_dir/intrinsics_matlab-cam1.json' -p action_master:=true -p action_trigger_rate:=$action_trigger_rate -p gev_scftd:=$((0 * scftd_step)); /bin/bash"
sleep 1

# Camera 2
serial="254300058"
gnome-terminal --tab --title=cam2 -- bash -c "ros2 run arena_camera_node start --ros-args -r __node:=arenacam2 $common_args -p serial:=$serial -p topic:=/arenacam2/image_raw -p camera_name:=arenacam2 -p camera_intrinsics_file:='$intrinsics_dir/intrinsics_matlab-cam2.json' -p gev_scftd:=$((1 * scftd_step)); /bin/bash"
sleep 1

# Camera 3
serial="254300053"
gnome-terminal --tab --title=cam3 -- bash -c "ros2 run arena_camera_node start --ros-args -r __node:=arenacam3 $common_args -p serial:=$serial -p topic:=/arenacam3/image_raw -p camera_name:=arenacam3 -p camera_intrinsics_file:='$intrinsics_dir/intrinsics_matlab-cam3.json' -p gev_scftd:=$((2 * scftd_step)); /bin/bash"
sleep 1

# Camera 4
serial="254300056"
gnome-terminal --tab --title=cam4 -- bash -c "ros2 run arena_camera_node start --ros-args -r __node:=arenacam4 $common_args -p serial:=$serial -p topic:=/arenacam4/image_raw -p camera_name:=arenacam4 -p camera_intrinsics_file:='$intrinsics_dir/intrinsics_matlab-cam4.json' -p gev_scftd:=$((3 * scftd_step)); /bin/bash"
sleep 1

# Camera 5
serial="254300055"
gnome-terminal --tab --title=cam5 -- bash -c "ros2 run arena_camera_node start --ros-args -r __node:=arenacam5 $common_args -p serial:=$serial -p topic:=/arenacam5/image_raw -p camera_name:=arenacam5 -p camera_intrinsics_file:='$intrinsics_dir/intrinsics_matlab-cam5.json' -p gev_scftd:=$((4 * scftd_step)); /bin/bash"
sleep 1

# Camera 6
serial="254300054"
gnome-terminal --tab --title=cam6 -- bash -c "ros2 run arena_camera_node start --ros-args -r __node:=arenacam6 $common_args -p serial:=$serial -p topic:=/arenacam6/image_raw -p camera_name:=arenacam6 -p camera_intrinsics_file:='$intrinsics_dir/intrinsics_matlab-cam6.json' -p gev_scftd:=$((5 * scftd_step)); /bin/bash"
