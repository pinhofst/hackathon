#!/bin/sh
# Restart station + simulator with the two-arm scene (two_arms_env.sh). SIMULATION ONLY.
here="$(cd "$(dirname "$0")" && pwd)"
. "$here/two_arms_env.sh"
exec "$here/restart_sim.sh"
