#!/bin/bash
# Bus-off on the Level 1 board by bit-rate mismatch (INS-2026-12-14-3): the CANable
# goes to 500 kbit/s for 2 s while the board sends at 250 kbit/s, three times.
# Run with sudo. Logs each switch, with epoch ms, to the file given as $1.
set -u
DEV=/dev/serial/by-id/usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_<serial>-if00
log() { echo "$(date +%s%3N) $*" | tee -a "$1"; }
up() { pkill -x slcand; sleep 0.5; slcand -o -c -s"$1" "$DEV" can0 && sleep 0.5 && ip link set can0 up; }
for i in 1 2 3; do
  sleep 15
  log "$1" "flip$i 500k start"; up 6
  sleep 2
  log "$1" "flip$i back to 250k"; up 5
done
log "$1" "done"
