# Source in a dedicated zsh terminal.
source /opt/ros/humble/setup.zsh || return 1
source "${${(%):-%x}:A:h}/install/local_setup.zsh" || return 1
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11${GAZEBO_RESOURCE_PATH:+:$GAZEBO_RESOURCE_PATH}
export GAZEBO_MASTER_URI=http://127.0.0.1:11352 GAZEBO_IP=127.0.0.1
export ROS_LOCALHOST_ONLY=1
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export ROBOSIM_OUTPUT="${${(%):-%x}:A:h}/build/runtime"
export OPENBLAS_NUM_THREADS=1
