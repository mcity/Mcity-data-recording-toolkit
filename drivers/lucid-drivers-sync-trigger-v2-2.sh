#!/bin/bash

# ROS2 Camera drivers for LUCID cameras - PTP + Scheduled Action Command sync.
#
# Launches all six cameras with trigger_mode=true, which (in this driver) means
# synchronized capture via PTP + scheduled GigE Vision action commands. Exactly
# ONE camera (cam1) is the action master: it owns the /trigger_all service and
# broadcasts the scheduled action command that fires every camera at the same
# instant in the OXTS RTK GPS timebase.
#
# Usage:
#   ./lucid-drivers-sync-trigger-v2.sh                    # auto exposure (target_brightness below)
#   ./lucid-drivers-sync-trigger-v2.sh --static 4000      # fixed 4000 us exposure on all six cameras
#   ./lucid-drivers-sync-trigger-v2.sh --static 4000 --rate 10
#   ./lucid-drivers-sync-trigger-v2.sh --static 500 --wb off
#
# Options:
#   --static <us>   Fixed exposure time in microseconds, same on every camera.
#                   Integer or decimal (4000 and 4000.0 both work).
#   --rate <hz>     Trigger rate on the master. Default: action_trigger_rate below.
#                   0 = one-shot only, fire manually with ./trigger-all.sh.
#   --wb <mode>     White balance mode on every camera: off, once or continuous.
#                   Not given = driver default (continuous).
#                     off        keep the balance currently stored in each camera
#                     once       each camera balances once at launch, then holds
#                     continuous each camera keeps adjusting (colour drifts)
#   --gamma <g>     Camera gamma. Default: gamma below (0.5). Use 1.0 for calibration sessions.
#   -h, --help      Show this help.
#
# Fire a synchronized shot with ./trigger-all.sh (or a steady rate with
# ./trigger-all-rate.sh / the action_trigger_rate config below).
#
# NOTE: this SUPERSEDES lucid-drivers-autoexposure-trigger-mode.sh. With the
# updated driver, trigger_mode=true performs action-command sync (not software
# trigger), so that older script would configure the cameras but never fire.
# Documentation: arena_camera_node/SYNC_TRIGGERING.md

##### CONFIG #####
# bayer_bggr8 matches a 180-deg flip (reverse_x + reverse_y) of the RGGB sensor.
# With NO flip, use bayer_rggb8. See SYNC_TRIGGERING.md (Bayer caveat).
pixelformat="bayer_bggr8"
#pixelformat="bayer_rggb8" # no-flip default, faster
#pixelformat="rgb8"
#pixelformat="bayer_rggb16"

# Default 0.5 for the auto-exposure tests. The calibration guide requires 1.0
# (linear output) for calibration and NuRec sessions: pass --gamma 1.0 for those.
gamma=0.5

# Exposure. Default is AUTO exposure driven by target_brightness. Pass
# --static <us> on the command line for a fixed exposure instead (recommended
# for calibration and for deterministic synchronized capture). In static mode
# target_brightness is not passed to the driver.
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

# In-driver continuous rate (Hz) on the master, so a fresh launch self-fires
# (needed for continuous recording). Override per run with --rate. Set to 0.0
# for one-shot only, then fire manually with ./trigger-all.sh.
action_trigger_rate=30.0

# Publisher QoS. For RECORDING, reliable avoids silently dropping frames when
# the six synchronized images burst into the recorder at once (best_effort
# discards on buffer overflow; reliable retransmits). keep_last with a depth of
# 30 holds 1 s of frames at 30 Hz, which absorbs transient stalls without
# unbounded memory growth. Set qos_reliability=best_effort for low-latency live
# viewing if you are not recording.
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

# Camera serials, cam1..cam6. cam1 is the action master.
serials=(254300057 254300058 254300053 254300056 254300055 254300054)

##################

usage() {
    sed -n '11,28p' "$0" | sed 's/^# \{0,1\}//'
}

is_number() {
    [[ "$1" =~ ^[0-9]+([.][0-9]+)?$ ]]
}

##### COMMAND LINE #####
static_mode=0         # 0 = auto exposure, 1 = --static given
static_exposure=""
wb_mode=""            # empty = do not pass white_balance_auto (driver default)

while [ $# -gt 0 ]; do
    case "$1" in
        --static|--rate)
            if [ $# -lt 2 ]; then echo "$1 needs a value."; echo; usage; exit 1; fi
            if [ "$1" = "--static" ]; then static_mode=1; static_exposure="$2"; else action_trigger_rate="$2"; fi
            shift 2 ;;
        --static=*) static_mode=1; static_exposure="${1#*=}"; shift ;;
        --gamma)
            if [ $# -lt 2 ]; then echo "$1 needs a value."; echo; usage; exit 1; fi
            gamma="$2"; shift 2 ;;
        --gamma=*)  gamma="${1#*=}"; shift ;;
        --wb)
            if [ $# -lt 2 ]; then echo "$1 needs a value."; echo; usage; exit 1; fi
            wb_mode="$2"; shift 2 ;;
        --wb=*)     wb_mode="${1#*=}"; shift ;;
        --rate=*)   action_trigger_rate="${1#*=}"; shift ;;
        -h|--help)  usage; exit 0 ;;
        *)          echo "Unknown argument: $1"; echo; usage; exit 1 ;;
    esac
done

if ! is_number "$gamma" || awk -v g="$gamma" 'BEGIN { exit !(g <= 0) }'; then
    echo "--gamma needs a positive number, e.g. --gamma 1.0 (got '$gamma')."
    exit 1
fi
# Passed with a decimal point in case the driver declares gamma as a double.
gamma=$(awk -v g="$gamma" 'BEGIN { printf "%.2f", g }')

if ! is_number "$action_trigger_rate"; then
    echo "--rate needs a number in Hz (got '$action_trigger_rate')."
    exit 1
fi
# The driver declares the rate as a double, so always pass it with a decimal point.
action_trigger_rate=$(awk -v r="$action_trigger_rate" 'BEGIN { printf "%.3f", r }')

if [ "$static_mode" -eq 1 ]; then
    if ! is_number "$static_exposure" || awk -v e="$static_exposure" 'BEGIN { exit !(e <= 0) }'; then
        echo "--static needs a positive exposure time in microseconds, e.g. --static 4000 (got '$static_exposure')."
        exit 1
    fi
    # The exposure must fit inside one trigger period, or the cameras skip triggers.
    if awk -v e="$static_exposure" -v r="$action_trigger_rate" 'BEGIN { exit !(r > 0 && e >= 1000000 / r) }'; then
        echo "Exposure ${static_exposure} us does not fit in one trigger period at ${action_trigger_rate} Hz."
        exit 1
    fi
    # The driver declares exposure_time as a double, so rclcpp rejects an integer
    # override like 4000. Always pass it with a decimal point.
    static_exposure=$(awk -v e="$static_exposure" 'BEGIN { printf "%.1f", e }')
    exposure_args="-p exposure_time:=$static_exposure"
    exposure_desc="STATIC ${static_exposure} us"
else
    exposure_args="-p target_brightness:=$target_brightness"
    exposure_desc="AUTO (target_brightness=$target_brightness)"
fi

# White balance. The driver parameter is white_balance_auto and takes the
# GenICam BalanceWhiteAuto names: Off, Once, Continuous.
wb_args=""
wb_desc="driver default (continuous)"
if [ -n "$wb_mode" ]; then
    case "${wb_mode,,}" in
        off)        wb_value="Off" ;;
        once)       wb_value="Once" ;;
        continuous) wb_value="Continuous" ;;
        *)          echo "--wb must be off, once or continuous (got '$wb_mode')."; exit 1 ;;
    esac
    wb_args="-p white_balance_auto:=$wb_value"
    wb_desc="$wb_value"
fi

# Staggering must also fit in the trigger period (see the note in CONFIG).
if awk -v s="$scftd_step" -v r="$action_trigger_rate" 'BEGIN { exit !(r > 0 && 5 * s >= 1000000000 / r) }'; then
    echo "WARNING: 5 * scftd_step does not fit in one trigger period at ${action_trigger_rate} Hz -- lower scftd_step."
fi

echo "Launching 6 cameras:"
echo "  exposure     : $exposure_desc"
echo "  white balance: $wb_desc"
echo "  gamma        : $gamma"
echo "  trigger rate : $action_trigger_rate Hz"
echo "  pixelformat  : $pixelformat"
echo

# Common args for every camera (trigger_mode on -> synchronized action capture).
common_args="-p pixelformat:=$pixelformat -p gamma:=$gamma $exposure_args $wb_args \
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

for i in "${!serials[@]}"; do
    n=$((i + 1))
    serial="${serials[$i]}"

    # Camera 1 is the ACTION MASTER (fires /trigger_all; broadcasts the action command).
    master_args=""
    if [ "$n" -eq 1 ]; then
        master_args="-p action_master:=true -p action_trigger_rate:=$action_trigger_rate"
    fi

    gnome-terminal --tab --title="cam$n" -- bash -c "ros2 run arena_camera_node start --ros-args -r __node:=arenacam$n $common_args -p serial:=$serial -p topic:=/arenacam$n/images -p camera_name:=arenacam$n $master_args -p gev_scftd:=$((i * scftd_step)); /bin/bash"

    if [ "$n" -lt "${#serials[@]}" ]; then
        sleep 1
    fi
done
