#!/bin/bash
# Sends an extended frame every 10 ms for $1 seconds; survives can0 going away and coming back.
end=$(( $(date +%s) + $1 ))
while [ $(date +%s) -lt $end ]; do
  echo "$(date +%s%3N) sender start" >> "$2"
  timeout $(( end - $(date +%s) )) cangen can0 -e -g 10 -I 18FEF1FC -L 8 -D r 2>>"$2"
  echo "$(date +%s%3N) sender stop rc=$?" >> "$2"; sleep 0.5
done
