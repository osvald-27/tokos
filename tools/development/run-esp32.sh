#!/usr/bin/env bash
cd "$(dirname "$0")/../.." || exit 1
IP=$(python3 -c 'import socket;s=socket.socket(2,2);s.connect(("10.255.255.255",1));print(s.getsockname()[0])') || exit 1
sed -i "s|\(TOKOS_SERVER_URL[[:space:]]*\)\"[^\"]*\"|\1\"http://$IP:8080\"|" firmware/esp32-main/main/secrets.h
echo "ESP32 will use http://$IP:8080"
exec zsh -ic 'getidf && eval "idf.py -C firmware/esp32-main -B bin/esp32-main -p /dev/ttyUSB0 flash monitor"'
