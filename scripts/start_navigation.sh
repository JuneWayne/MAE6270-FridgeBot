#!/usr/bin/env bash
set -e
if (( $# )); then
    echo 'Use: bash scripts/start_navigation.sh' >&2
    exit 2
fi
source "$(dirname -- "${BASH_SOURCE[0]}")/ros_env.sh"

# Apply the robot settings to the installed Jazzy parameters for this run
bringup=$(ros2 pkg prefix --share nav2_bringup)
params=$(mktemp --suffix=.yaml)
trap 'rm -f -- "$params"' EXIT
python3 -m fridgebot.navigation.navigation_params "$bringup/params/nav2_params.yaml" "$params"

# SLAM Toolbox supplies the live map and the transform from map to odom
ros2 launch ./launch/navigation.launch.xml params_file:="$params"
