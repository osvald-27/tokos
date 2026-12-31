#!/usr/bin/env bash
cd "$(dirname "$0")/../.." || exit 1
command -v gz >/dev/null || for f in /opt/ros/*/setup.bash; do [ -f "$f" ] && source "$f"; done
if command -v gz >/dev/null; then
  GZ_SIM_RESOURCE_PATH="$PWD/simulation/gazebo/models" exec gz sim -r simulation/gazebo/worlds/printer_lab.sdf
fi
echo "No local Gazebo, using Docker (first time takes several minutes)"
xhost +local: >/dev/null
docker compose -f infra/docker/sim.compose.yml up -d
exec docker compose -f infra/docker/sim.compose.yml exec sim bash -c 'source /opt/ros/jazzy/setup.bash; GZ_SIM_RESOURCE_PATH=/tokos/simulation/gazebo/models exec gz sim -r /tokos/simulation/gazebo/worlds/printer_lab.sdf'
