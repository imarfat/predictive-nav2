#!/usr/bin/env bash
# Run in a sourced overlay. Give each sweep a new output directory.
set -eu
output=${1:-runs/dev-$(date -u +%Y%m%dT%H%M%SZ)}
shift || true
if [[ $# == 0 ]]; then set -- 42; fi
if [[ -e "$output" ]]; then
    echo "Output path already exists: $output" >&2
    exit 2
fi
mkdir -p "$output"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-73}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for seed in "$@"; do
    for name in static crossing head_on multiple occluded; do
        export GZ_PARTITION="predictive_$$_${name}_${seed}"
        ros2 launch predictive_nav_bench baseline.launch.py \
            scenario:="$name" seed:="$seed" output:="$output" headless:=true
        if [[ ! -s "$output/$name-$seed/result.json" ]]; then
            echo "Missing result from $name-$seed" >&2
            exit 2
        fi
    done
done
python3 "$(dirname "$0")/report.py" "$output"
