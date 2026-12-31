#!/usr/bin/env bash
cd "$(dirname "$0")/../.." || exit 1
pkill -f mock_cloud_server.py; sleep 1
IP=$(hostname -I | awk '{print $1}')
echo "Open on your phone: http://$IP:8080"
exec python3 tools/protocol-testing/mock_cloud_server.py --port 8080
