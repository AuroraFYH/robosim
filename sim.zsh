#!/usr/bin/env zsh
cd "${0:A:h}" || exit 1
source ./env.zsh || exit 1
exec ros2 launch robot_gazebo sim.launch.py "$@"
