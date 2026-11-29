# Scene for the left-to-right demo: source this, then ./restart_sim.sh
# The stand's caster centre sits under the peg line; pegs every 130 mm along the desk edge.
export WHEELS_CASTERS=4 WHEELS_ARM_OFFSET=-0.24 WHEELS_FRICTIONLOSS=${WHEELS_FRICTIONLOSS:-6}
export WHEELS_PEG_COUNT=7 WHEELS_PEG_X=0.24 WHEELS_PEG_Y=-0.38 WHEELS_PEG_SPACING=0.13
export WHEELS_BAR_DISTANCE=0.57 WHEELS_OBJECT_DISTANCE=0.31 WHEELS_OBJECT_Y=0.38
export WHEELS_BASKET_X=0.31 WHEELS_BASKET_Y=-0.33 WHEELS_OVERVIEW_DISTANCE=1.7
