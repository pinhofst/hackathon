#!/bin/sh
# Run a client script against simulated instance C: ./c.sh [--restart] script.py args...
cd "$(dirname "$0")"
. ./instance_c.sh
if [ "$1" = "--restart" ]; then shift; ./restart_sim.sh; fi
[ $# -gt 0 ] && exec uv run -q --no-project --python 3.12 --with "hebbian-rua[gemini]==0.1.8" python "$@"
