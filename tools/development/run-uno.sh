#!/usr/bin/env bash
cd "$(dirname "$0")/../.." || exit 1
command -v gz >/dev/null || for f in /opt/ros/*/setup.bash; do [ -f "$f" ] && source "$f"; done
pkill -f hil_gazebo_bridge.py; sleep 1
exec python3 tools/protocol-testing/hil_gazebo_bridge.py --gazebo
