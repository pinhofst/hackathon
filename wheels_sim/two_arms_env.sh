# Two SO-101 arms on one wheeled base at a long desk: desk2d_env.sh's casters and desk, the
# bimanual profile (arms at y = +-0.19 m), a wider base top so both arms stand on it, and one
# cube straight ahead of the left arm.
export WHEELS_CASTERS=4 WHEELS_FRICTIONLOSS=3 WHEELS_ARM_OFFSET=-0.15 WHEELS_MASS=6
export WHEELS_BAR_DISTANCE=0.79 WHEELS_PEG_COUNT=0
export WHEELS_DESK_Y=0.30 WHEELS_DESK_HALF_WIDTH=0.72
export WHEELS_OVERVIEW_DISTANCE=1.9
export WHEELS_TOP_LENGTH=0.48 WHEELS_TOP_WIDTH=0.62
export WHEELS_OBJECT_DISTANCE=0.30 WHEELS_OBJECT_Y=0.19 WHEELS_EXTRA_OBJECTS=""
export WHEELS_PROFILE=${WHEELS_PROFILE:-$HOME/rua/examples/mujoco_sim/profiles/bimanual.toml}
