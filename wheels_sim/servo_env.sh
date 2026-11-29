# The wheeled box with a table leg somewhere ahead that nobody has measured for the agent:
# 340 mm ahead and 45 mm to the left of the arm's centre line.
. ./box_env.sh
export WHEELS_ANCHOR=leg WHEELS_LEG_WIDTH=0.04 WHEELS_PEG_COUNT=1 WHEELS_PEG_X=0.34 WHEELS_PEG_Y=0.045
export WHEELS_OBJECT_DISTANCE=0 WHEELS_OVERVIEW_DISTANCE=1.0
