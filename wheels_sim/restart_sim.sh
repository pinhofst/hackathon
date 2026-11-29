#!/bin/sh
# Restart the local station and the cart simulator together (v0.1.8 does not
# take a simulator back after it disconnects). SIMULATION ONLY: the profile has no real arm.
# Usage: WHEELS_FRICTIONLOSS=8 WHEELS_DAMPING=10 ./restart_sim.sh
here="$(cd "$(dirname "$0")" && pwd)"
rua="${RUA_ROOT:-$HOME/rua}"
sockets="${WHEELS_SOCKETS:-/tmp/hebbian-station}"
logs="${WHEELS_LOGS:-/tmp}"
# A second instance needs its own WHEELS_SOCKETS, WHEELS_HTTP and WHEELS_MEDIA; clients then
# need HEBBIAN_STATION_URL=http://$WHEELS_HTTP and the same WHEELS_SOCKETS.
http="${WHEELS_HTTP:-127.0.0.1:8792}"
media="${WHEELS_MEDIA:-127.0.0.1:8781}"
tag="$(basename "$sockets")"
# Anchored at the end of the command line, so /tmp/x does not also match /tmp/x-b.
pkill -f "$here/run.py --socket-directory $sockets\$" 2>/dev/null
pkill -f "rua serve .*--work-directory $sockets\$" 2>/dev/null
sleep 1
rm -f "$sockets/cart_state.json"
nohup uvx --python 3.12 --from hebbian-rua==0.1.8 rua serve --local-only-no-remote-cameras \
  --no-recording --simulator-connect-seconds 120 \
  --http-address "$http" --media-address "$media" \
  --profile "${WHEELS_PROFILE:-$rua/examples/mujoco_sim/profiles/single.toml}" \
  --work-directory "$sockets" > "$logs/$tag-station.log" 2>&1 &
until grep -q "Waiting for the simulator" "$logs/$tag-station.log" 2>/dev/null; do sleep 0.3; done
nohup uv run --project "$rua/examples/mujoco_sim" --locked \
  python "$here/run.py" --socket-directory "$sockets" > "$logs/$tag-sim.log" 2>&1 &
until [ -f "$sockets/cart_state.json" ]; do sleep 0.3; done
echo "station and simulator ready: frictionloss=${WHEELS_FRICTIONLOSS:-default} damping=${WHEELS_DAMPING:-default}"
