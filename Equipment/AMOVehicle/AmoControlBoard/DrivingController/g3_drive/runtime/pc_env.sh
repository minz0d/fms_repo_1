# Source the ROS environment without loading another project's driving code.
source /opt/ros/jazzy/setup.bash || return 1
if [[ -n "${AMODE_ROS_SETUP:-}" ]]; then
    source "$AMODE_ROS_SETUP" || return 1
fi
export ROS_DOMAIN_ID=30
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export PYTHONNOUSERSITE=1
export AMODE_PC="$HOME/amode_pc" AMODE_PH="$HOME/amode_pc/pinky_home"
