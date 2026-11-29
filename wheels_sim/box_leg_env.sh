# The wheeled box facing a table leg it can grip, with a cube on a stool beyond reach.
# Dimensions are guesses from a photo. Source this, then ./restart_sim.sh
. ./box_env.sh
export WHEELS_ANCHOR=leg WHEELS_BAR_DISTANCE=0.36 WHEELS_LEG_WIDTH=0.04
export WHEELS_OBJECT_DISTANCE=0.46 WHEELS_OBJECT_Y=0.20 WHEELS_OVERVIEW_DISTANCE=1.3
# The lid is 380 mm wide: keep the drop-off 40 mm in from its edge.
export WHEELS_TRAY_X=0.02 WHEELS_TRAY_Y=-0.15
