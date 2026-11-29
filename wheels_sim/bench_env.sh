# Long-horizon scene: the wheeled box along a low bench 1.5 m wide, wheels along the bench, no
# anchors at all; three cubes spread along it, two of them out of reach. The box is weighted
# here (8 kg, 3 N to roll, 24 N to skid): a lighter one turned 12 degrees in three strokes.
. ./box_side_env.sh
export WHEELS_ANCHOR=desk WHEELS_PEG_COUNT=0 WHEELS_BAR_DISTANCE=0.78
export WHEELS_MASS=8 WHEELS_FRICTIONLOSS=3 WHEELS_SKID=24
export WHEELS_DESK_Y=0.38 WHEELS_DESK_HALF_WIDTH=0.78
export WHEELS_OBJECT_DISTANCE=0.33 WHEELS_OBJECT_Y=0.0 WHEELS_EXTRA_OBJECTS="0.33,0.42;0.33,0.80"
export WHEELS_TRAY_X=0.0 WHEELS_TRAY_Y=-0.19 WHEELS_OVERVIEW_DISTANCE=1.9
