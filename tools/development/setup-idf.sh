#!/usr/bin/env bash

IDF_VERSION="${IDF_VERSION:-v6.1}"
IDF_ACTIVATE="${IDF_ACTIVATE:-$HOME/.espressif/tools/activate_idf_$IDF_VERSION.sh}"
IDF_BASE="${IDF_BASE:-$HOME/.espressif/$IDF_VERSION}"
IDF_PATH="${IDF_PATH:-$IDF_BASE/esp-idf}"
TARGETS="${TARGETS:-esp32,esp32s3}"
REPO_URL="https://github.com/espressif/esp-idf.git"

if [ -f "$IDF_ACTIVATE" ] || [ -f "$IDF_PATH/export.sh" ]; then
    echo "ESP-IDF $IDF_VERSION is already installed."
else
    echo "=== Installing ESP-IDF $IDF_VERSION into $IDF_PATH ==="
    if command -v apt-get >/dev/null 2>&1; then
        echo "Installing Linux build dependencies (may prompt for sudo)..."
        sudo apt-get update && \
        sudo apt-get install -y git wget flex bison gperf python3 python3-pip python3-venv cmake ninja-build ccache libffi-dev libssl-dev dfu-util libusb-1.0-0
    fi
    mkdir -p "$IDF_BASE"
    git clone -b "$IDF_VERSION" --recursive "$REPO_URL" "$IDF_PATH" && \
    "$IDF_PATH/install.sh" "$TARGETS"
    echo "=== Setup complete! Run 'make main-build' to compile. ==="
fi
