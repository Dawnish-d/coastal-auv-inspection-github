#!/usr/bin/env bash
set -e
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_DOMAIN_ID=51
export IGN_IP=127.0.0.1
export IGN_PARTITION="${COASTAL_PARTITION:-coastal_auv_v2_$$}"
export QT_QPA_PLATFORM=xcb
export LP_NUM_THREADS=2
export OMP_NUM_THREADS=1
export COASTAL_RESULTS="${COASTAL_RESULTS:-$workspace/results/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$COASTAL_RESULTS"
printf 'export ROS_DOMAIN_ID=%q\nexport IGN_IP=%q\nexport IGN_PARTITION=%q\n' "$ROS_DOMAIN_ID" "$IGN_IP" "$IGN_PARTITION" > "$COASTAL_RESULTS/runtime.env"
exec ros2 launch coastal_auv inspection.launch.py full:=true "$@"
