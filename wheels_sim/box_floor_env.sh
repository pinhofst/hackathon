# The wheeled box next to a table leg, with a 12 cm tall object standing on the floor.
. "$(dirname "$0" 2>/dev/null || echo .)/box_env.sh" 2>/dev/null || . ./box_env.sh
export WHEELS_ANCHOR=leg WHEELS_BAR_DISTANCE=0.21 WHEELS_LEG_WIDTH=0.04
export WHEELS_OBJECT_ON_FLOOR=1 WHEELS_OBJECT_WIDTH=0.05 WHEELS_OBJECT_HEIGHT=0.12
export WHEELS_OBJECT_DISTANCE=0.29 WHEELS_OBJECT_Y=0.20
export WHEELS_PROFILE="$PWD/profiles/box.toml"
