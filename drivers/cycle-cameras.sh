#!/bin/bash
# Power-cycle Lucid cameras by toggling PoE on their MikroTik switch ports,
# then wait until each camera answers ping normally again.
#
# Use when a camera is stuck (driver fails with timeouts, ping shows ~300 ms
# and packet loss). Stop those cameras' driver tabs (Ctrl+C) first.
#
# Usage:
#   ./cycle-cameras.sh          # all six
#   ./cycle-cameras.sh 2        # just cam2 (the other drivers can keep running)
#   ./cycle-cameras.sh 2 5      # cam2 and cam5
# Needs SSH access to the switch (asks for the password unless you have a key).

##### CONFIG #####
SWITCH_HOST="192.168.50.2"
SWITCH_USER="admin"
POE_OFF_SECONDS=5
BOOT_TIMEOUT=90   # seconds to wait for each camera to come back

# camera number -> switch port and camera IP
PORT=( "" ether2 ether4 ether6 ether8 ether10 ether12 )
IP=(   "" 192.168.50.11 192.168.50.12 192.168.50.13 192.168.50.14 192.168.50.15 192.168.50.16 )
##################

cams=("$@")
[[ ${#cams[@]} -eq 0 ]] && cams=(1 2 3 4 5 6)

for n in "${cams[@]}"; do
  if [[ ! "$n" =~ ^[1-6]$ ]]; then
    echo "Unknown camera '$n'. Use camera numbers 1-6, or no argument for all six." >&2
    exit 1
  fi
  # Match the driver executable itself (".../arena_camera_node/start ..."), not
  # the tab's wrapper shell, whose command line also contains the node name.
  if pgrep -f "arena_camera_node/start .*__node:=arenacam$n( |$)" >/dev/null; then
    echo "cam$n's driver is still running. Ctrl+C its tab first, then rerun." >&2
    exit 1
  fi
done

# One SSH session: power-cycle the requested ports.
cmds=""
for n in "${cams[@]}"; do
  cmds+="/interface ethernet poe power-cycle ${PORT[$n]} duration=${POE_OFF_SECONDS}s; "
done
echo "Power-cycling cam(s) ${cams[*]} for ${POE_OFF_SECONDS}s..."
if ! ssh -o ConnectTimeout=5 "$SWITCH_USER@$SWITCH_HOST" "$cmds"; then
  echo "SSH to the switch failed. Nothing was power-cycled." >&2
  exit 1
fi

# Wait for each camera to boot and answer ping quickly (< 5 ms avg, no loss).
sleep "$POE_OFF_SECONDS"
status=0
for n in "${cams[@]}"; do
  echo -n "cam$n: waiting for ${IP[$n]} "
  deadline=$((SECONDS + BOOT_TIMEOUT))
  ok=0
  while (( SECONDS < deadline )); do
    out=$(ping -c 5 -i 0.2 -q -W 1 "${IP[$n]}" 2>/dev/null)
    loss=$(grep -o '[0-9.]*% packet loss' <<<"$out" | cut -d% -f1)
    avg=$(awk -F'/' '/rtt/ {print $5}' <<<"$out")
    if [[ "$loss" == "0" ]] && awk -v a="$avg" 'BEGIN{exit !(a < 5)}'; then
      ok=1; break
    fi
    echo -n "."
    sleep 2
  done
  if (( ok )); then
    echo " back (${avg} ms)"
  else
    echo " NOT healthy after ${BOOT_TIMEOUT}s (last: ${loss:-?}% loss, ${avg:-?} ms)"
    status=1
  fi
done

if (( status == 0 )); then
  if [[ $# -eq 0 ]]; then
    echo "All six cameras are back. Relaunch with: ./lucid-drivers-sync-trigger.sh"
  else
    echo "Camera(s) back. Relaunch with: ./lucid-drivers-sync-trigger.sh ${cams[*]}"
  fi
else
  echo "Some cameras did not come back. Try running this again, or check them at the switch." >&2
fi
exit $status
