#!/bin/sh
# Restart the local station and the cart simulator together (v0.1.8 does not
# take a simulator back after it disconnects). SIMULATION ONLY: the profile has no real arm.
# Usage: WHEELS_FRICTIONLOSS=8 WHEELS_DAMPING=10 ./restart_sim.sh
here="$(cd "$(dirname "$0")" && pwd)"
rua="${RUA_ROOT:-$HOME/rua}"
sockets="${WHEELS_SOCKETS:-/tmp/hebbian-station}"
logs="${WHEELS_LOGS:-/tmp}"
pkill -f "$here/run.py" 2>/dev/null
pkill -f "rua serve .*--work-directory $sockets" 2>/dev/null
sleep 1
rm -f "$sockets/cart_state.json"
nohup uvx --python 3.12 --from hebbian-rua==0.1.8 rua serve --local-only-no-remote-cameras \
  --no-recording --simulator-connect-seconds 120 \
  --profile "$rua/examples/mujoco_sim/profiles/single.toml" \
  --work-directory "$sockets" > "$logs/wheels-station.log" 2>&1 &
until grep -q "Waiting for the simulator" "$logs/wheels-station.log" 2>/dev/null; do sleep 0.3; done
nohup uv run --project "$rua/examples/mujoco_sim" --locked \
  python "$here/run.py" --socket-directory "$sockets" > "$logs/wheels-sim.log" 2>&1 &
until [ -f "$sockets/cart_state.json" ]; do sleep 0.3; done
echo "station and simulator ready: frictionloss=${WHEELS_FRICTIONLOSS:-default} damping=${WHEELS_DAMPING:-default}"
