#!/usr/bin/env zsh
source "${0:A:h:h}/env.zsh" || exit 1
[[ -f "$1/metadata.yaml" ]] || { echo 'Pass the bag directory'; exit 1; }
# The recorded /clock is the sole time source. Do not also pass --clock.
export ROS_DOMAIN_ID=43
exec ros2 bag play "$1" --delay 2 --rate "${2:-1.0}"
