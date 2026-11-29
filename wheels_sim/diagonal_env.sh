# The real layout, as described: the arm clamped near a corner of the box, facing along the
# wheels; a table leg 300 mm ahead and 150 mm to the left of the arm, so diagonal to it.
# Box size is still a guess.
. ./box_env.sh
export WHEELS_ARM_OFFSET=-0.10 WHEELS_ARM_Y=0.14 WHEELS_ARM_YAW=0
export WHEELS_ANCHOR=leg WHEELS_LEG_WIDTH=0.04 WHEELS_PEG_COUNT=1 WHEELS_PEG_X=0.30 WHEELS_PEG_Y=0.29
export WHEELS_OBJECT_DISTANCE=0
