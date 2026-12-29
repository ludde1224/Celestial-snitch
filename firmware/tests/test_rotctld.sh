#!/bin/sh
# Runs Hamlib's own rotctld against the simulated head.
# usage: tests/test_rotctld.sh path/to/gungnir-sim      (needs rotctl, rotctld)
set -eu
log=$(mktemp)
"$1" >"$log" &
sim=$!
rot=
trap 'kill $sim $rot 2>/dev/null; rm -f "$log"' EXIT
sleep 1
dev=$(sed -n 's/^Simulated head on //p' "$log")
rotctld -m 202 -r "$dev" -T 127.0.0.1 -t 45330 &
rot=$!
sleep 1
ask() { rotctl -m 2 -r 127.0.0.1:45330 "$@"; }
near() { # name got want
    echo "$1: $2 (expected $3)"
    awk -v a="$2" -v b="$3" 'BEGIN { d = a - b; exit !(d < 0.5 && d > -0.5) }'
}
ask P 200 30
sleep 7
set -- $(ask p)
near azimuth "$1" 200
near elevation "$2" 30
ask P 260 60
sleep 2
ask S
sleep 2
set -- $(ask p)
stopped=$1
sleep 1
set -- $(ask p)
near "stays stopped" "$1" "$stopped"
awk -v a="$1" 'BEGIN { exit !(a > 205 && a < 250) }'
echo "rotctld: ok"
