#!/usr/bin/env bash
# Start RViz in WSL; launch the stdio bridge from Windows using --wsl.
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
task_logs="$task_dir/../../output/radxa_media/robot2/vl53l7cx-driver"
mkdir -p "$task_logs"
config="${1:-tof.rviz}"
case "$config" in tof.rviz|rgbd.rviz) ;; *) exit 2 ;; esac
exec rviz2 -d "$task_dir/$config" >"$task_logs/$config.log" 2>&1
