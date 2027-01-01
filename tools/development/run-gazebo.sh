#!/usr/bin/env bash
cd "$(dirname "$0")/../.." || exit 1
command -v gz >/dev/null || for f in /opt/ros/*/setup.bash; do [ -f "$f" ] && source "$f"; done

if command -v gz >/dev/null; then
  export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
  GZ_SIM_RESOURCE_PATH="$PWD/simulation/gazebo/models" exec gz sim -r --render-engine ogre simulation/gazebo/worlds/printer_lab.sdf
fi

xhost +local: >/dev/null
docker compose -f infra/docker/sim.compose.yml down
docker compose -f infra/docker/sim.compose.yml up -d
exec docker compose -f infra/docker/sim.compose.yml exec -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_QPA_PLATFORM=xcb sim bash -c 'source /opt/ros/jazzy/setup.bash; GZ_SIM_RESOURCE_PATH=/tokos/simulation/gazebo/models exec gz sim -r --render-engine ogre /tokos/simulation/gazebo/worlds/printer_lab.sdf'
