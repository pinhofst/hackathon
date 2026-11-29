# Over-desk scene: a C-shaped stand on casters (3 N to move, rolls any way) whose top is 45 mm
# ABOVE the desk and overhangs it as the stand rolls in; the post is at the back, behind the arm,
# and the feet run forward under the desk. Three cubes: one in reach, one 420 mm along the desk,
# one 420 mm along and 620 mm deep. No anchors: the arm paddles on the desk top, below its base.
_here="$(cd "$(dirname "${BASH_SOURCE:-$0}")" && pwd)"
export WHEELS_CASTERS=4 WHEELS_FRICTIONLOSS=3 WHEELS_ARM_OFFSET=-0.15 WHEELS_MASS=6
export WHEELS_DESK_RISE=-0.045 WHEELS_POST_X=back
export WHEELS_BAR_DISTANCE=0.79 WHEELS_PEG_COUNT=0
export WHEELS_DESK_Y=0.30 WHEELS_DESK_HALF_WIDTH=0.72
export WHEELS_OBJECT_DISTANCE=0.33 WHEELS_OBJECT_Y=0.0 WHEELS_EXTRA_OBJECTS="0.33,0.42;0.62,0.42"
export WHEELS_OVERVIEW_DISTANCE=1.9
export WHEELS_PROFILE="$_here/profiles/desk_over.toml"
