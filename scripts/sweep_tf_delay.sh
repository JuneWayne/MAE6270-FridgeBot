#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/ros_env.sh"
# Keep two sweeps on this robot from starting competing SLAM publishers
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/fridgebot-tf-sweep-${UID}-${ROS_DOMAIN_ID}.lock"
flock -n 9 || { echo 'Another transform test is running' >&2; exit 1; }
exec python3 -m fridgebot.navigation.sweep_tf_delay "$@"
