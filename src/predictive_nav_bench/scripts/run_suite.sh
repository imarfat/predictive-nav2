#!/usr/bin/env bash
# Keep the existing ROS entry point and let one supervisor own signals and exit codes.
exec python3 "$(dirname "$0")/suite.py" "$@"
