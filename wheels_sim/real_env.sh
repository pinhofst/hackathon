# Source this in the terminal that talks to the REAL arm:  . ./real_env.sh
# The real station is kept on its own port so nothing meant for a simulator can reach it.
export HEBBIAN_STATION_URL=http://127.0.0.1:8800
export HEBBIAN_MEDIA_SERVER=http://127.0.0.1:8801
# Point the simulator ground-truth reader at a folder that does not exist, so no stale
# simulator file can leak into a real run.
export WHEELS_SOCKETS=/nonexistent-no-simulator-on-hardware
rt() { uv run -q --no-project --python 3.12 --with 'hebbian-rua[gemini]==0.1.8' python real_test.py "$@" --real; }
ra() { uv run -q --no-project --python 3.12 --with 'hebbian-rua[gemini]==0.1.8' python real_agent.py "$@" --real; }
echo "real station: $HEBBIAN_STATION_URL   commands: rt <step> [...]   ra \"task\" --taught FILE [...]"
