#!/usr/bin/env zsh
# Explicitly opt in. Always bound the recording by a wall-clock timeout.
dir="${0:A:h:h}"
source "$dir/env.zsh" || exit 1
seconds=${1:-4}
bag=${2:-"$dir/log/short_$(date +%Y%m%d_%H%M%S)"}
[[ "$seconds" == <2-30> ]] || { echo 'Specify 2 to 30 wall seconds'; exit 1; }
[[ ! -e "$bag" ]] || { echo 'Choose a new bag path'; exit 1; }
mkdir -p "${bag:h}" || exit 1
free_kb=$(df -Pk "${bag:h}" | awk 'END {print $4}')
((free_kb > 1024*1024 + seconds*150*1024)) || { echo 'Insufficient disk space'; exit 1; }
timeout --signal=INT --kill-after=10s "${seconds}s" ros2 bag record --use-sim-time \
  --max-cache-size 100000000 -o "$bag" /clock /tf_static /ground_truth/odom \
  /ground_truth/imu_odom /ground_truth/path /camera/camera/imu \
  /camera/camera/{infra1,infra2,depth}/{image_rect_raw,camera_info} \
  /camera/camera/{color,aligned_depth_to_color}/{image_raw,camera_info}
rc=$?
((rc==0 || rc==124)) || exit "$rc"
[[ -s "$bag/metadata.yaml" ]] || exit 1
cp "$ROBOSIM_OUTPUT/calibration.yaml" "$bag/calibration.yaml"
ros2 bag info "$bag"
