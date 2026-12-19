#!/usr/bin/env zsh
cd "${0:A:h}" || exit 1
source ./env.zsh || exit 1
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true
