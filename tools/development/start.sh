#!/usr/bin/env bash
cd "$(dirname "$0")/../.." || exit 1
NAME="$(hostname).local"
sed -i "s|\(TOKOS_SERVER_URL[[:space:]]*\)\"[^\"]*\"|\1\"http://$NAME:8080\"|" firmware/esp32-main/main/secrets.h

pkill -f mock_cloud_server.py
pkill -f hil_gazebo_bridge.py
trap 'kill $(jobs -p) 2>/dev/null' EXIT

GZ_SIM_RESOURCE_PATH="$PWD/simulation/gazebo/models" gz sim -r simulation/gazebo/worlds/printer_lab.sdf > /tmp/tokos_gazebo.log 2>&1 &
python3 tools/protocol-testing/mock_cloud_server.py --port 8080 > /tmp/tokos_server.log 2>&1 &
python3 tools/protocol-testing/hil_gazebo_bridge.py --port /dev/ttyACM0 --baud 9600 --hz 5 --gazebo > /tmp/tokos_bridge.log 2>&1 &
sleep 8

IP=$(hostname -I | awk '{print $1}')
echo "On your phone: http://$IP:8080  (sliders: http://$IP:8090)"
echo "Ctrl + ] stops everything"
sleep 3
zsh -ic 'getidf && eval "idf.py -C firmware/esp32-main -B bin/esp32-main -p /dev/ttyUSB0 flash monitor"'
