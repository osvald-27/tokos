#!/usr/bin/env bash
# Starts Gazebo, the server, the bridge and the ESP32. Ctrl + ] stops everything.
cd "$(dirname "$0")/../.." || exit 1

IP=$(python3 -c 'import socket;s=socket.socket(2,2);s.connect(("10.255.255.255",1));print(s.getsockname()[0])') \
  || { echo "Connect the laptop to the hotspot first."; exit 1; }
sed -i "s|\(TOKOS_SERVER_URL[[:space:]]*\)\"[^\"]*\"|\1\"http://$IP:8080\"|" firmware/esp32-main/main/secrets.h
for p in /dev/ttyACM0 /dev/ttyUSB0; do
  [ -e "$p" ] || { echo "$p is missing. Plug in both boards."; exit 1; }
done

pkill -f mock_cloud_server.py
pkill -f hil_gazebo_bridge.py
trap 'kill $(jobs -p) 2>/dev/null' EXIT

if command -v gz >/dev/null; then
  GZ_SIM_RESOURCE_PATH="$PWD/simulation/gazebo/models" gz sim -r simulation/gazebo/worlds/printer_lab.sdf > /tmp/tokos_gazebo.log 2>&1 &
else
  echo "Starting Gazebo in Docker (the first time takes several minutes)..."
  xhost +local: >/dev/null
  docker compose -f infra/docker/sim.compose.yml up -d
  docker compose -f infra/docker/sim.compose.yml exec -d sim bash -c 'source /opt/ros/jazzy/setup.bash; GZ_SIM_RESOURCE_PATH=/tokos/simulation/gazebo/models gz sim -r /tokos/simulation/gazebo/worlds/printer_lab.sdf > /tmp/gazebo.log 2>&1'
fi
python3 tools/protocol-testing/mock_cloud_server.py --port 8080 > /tmp/tokos_server.log 2>&1 &
python3 tools/protocol-testing/hil_gazebo_bridge.py --gazebo > /tmp/tokos_bridge.log 2>&1 &
sleep 8
for f in mock_cloud_server hil_gazebo_bridge; do
  pgrep -f $f.py >/dev/null || { echo "$f did not start:"; tail -n 15 /tmp/tokos_server.log /tmp/tokos_bridge.log; exit 1; }
done

echo "Phone: http://$IP:8080    Sliders: http://$IP:8090"
sleep 3
zsh -ic 'getidf && eval "idf.py -C firmware/esp32-main -B bin/esp32-main -p /dev/ttyUSB0 flash monitor"'
