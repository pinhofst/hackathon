# Source me: point every client and restart_sim.sh at simulated instance C (SIMULATION ONLY).
export WHEELS_SOCKETS=/private/tmp/hebbian-station-c WHEELS_HTTP=127.0.0.1:8794 WHEELS_MEDIA=127.0.0.1:8783
export WHEELS_LOGS=/private/tmp
export HEBBIAN_STATION_URL=http://127.0.0.1:8794 HEBBIAN_MEDIA_SERVER=http://127.0.0.1:8783
. ./demo_env.sh
CLIENT="uv run -q --no-project --python 3.12 --with hebbian-rua[gemini]==0.1.8 python"
