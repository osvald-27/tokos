SHELL := /usr/bin/env bash
.DEFAULT_GOAL := build

IDF_VERSION  ?= v6.1
IDF_ACTIVATE ?= $(HOME)/.espressif/tools/activate_idf_$(IDF_VERSION).sh
IDF_PATH     ?= $(HOME)/.espressif/$(IDF_VERSION)/esp-idf
BIN_DIR      := $(CURDIR)/bin

# Automatically sources ESP-IDF in the subshell if idf.py is not already active
define RUN_IDF
	@if ! command -v idf.py >/dev/null 2>&1; then \
		if [ -f "$(IDF_ACTIVATE)" ]; then \
			source "$(IDF_ACTIVATE)" >/dev/null; \
		elif [ -f "$(IDF_PATH)/export.sh" ]; then \
			source "$(IDF_PATH)/export.sh" >/dev/null; \
		else \
			echo "ERROR: ESP-IDF $(IDF_VERSION) not found."; \
			echo "Run 'make setup-idf' first."; \
			exit 1; \
		fi; \
	fi; \
	$(1)
endef

.PHONY: help setup-idf build clean \
        main-build main-flash main-monitor main-menuconfig \
        vision-build vision-flash vision-monitor vision-menuconfig

help: ## Show all available build targets
	@grep -E '^[a-zA-Z0-9_-]+:.*?## .*$$' $(MAKEFILE_LIST) | awk 'BEGIN {FS = ":.*?## "}; {printf "  \033[36m%-20s\033[0m %s\n", $$1, $$2}'

setup-idf: ## One-time setup to install ESP-IDF $(IDF_VERSION)
	@./tools/development/setup-idf.sh

build: main-build vision-build ## Build all firmware targets into ./bin

# --- ESP32-Main ---
main-build: ## Compile esp32-main into ./bin/esp32-main
	$(call RUN_IDF, idf.py -C firmware/esp32-main -B $(BIN_DIR)/esp32-main build)

main-flash: ## Flash and open serial monitor for esp32-main (optional: PORT=/dev/ttyUSB0)
	$(call RUN_IDF, idf.py -C firmware/esp32-main -B $(BIN_DIR)/esp32-main $(if $(PORT),-p $(PORT)) flash monitor)

main-monitor: ## Open serial monitor for esp32-main (optional: PORT=/dev/ttyUSB0)
	$(call RUN_IDF, idf.py -C firmware/esp32-main -B $(BIN_DIR)/esp32-main $(if $(PORT),-p $(PORT)) monitor)

main-menuconfig: ## Open menuconfig for esp32-main and save to sdkconfig.defaults
	$(call RUN_IDF, idf.py -C firmware/esp32-main -B $(BIN_DIR)/esp32-main menuconfig && idf.py -C firmware/esp32-main -B $(BIN_DIR)/esp32-main save-defconfig)

# --- ESP32-Vision ---
vision-build: ## Compile esp32-vision into ./bin/esp32-vision
	$(call RUN_IDF, idf.py -C firmware/esp32-vision -B $(BIN_DIR)/esp32-vision build)

vision-flash: ## Flash and open serial monitor for esp32-vision (optional: PORT=/dev/ttyACM0)
	$(call RUN_IDF, idf.py -C firmware/esp32-vision -B $(BIN_DIR)/esp32-vision $(if $(PORT),-p $(PORT)) flash monitor)

vision-monitor: ## Open serial monitor for esp32-vision (optional: PORT=/dev/ttyACM0)
	$(call RUN_IDF, idf.py -C firmware/esp32-vision -B $(BIN_DIR)/esp32-vision $(if $(PORT),-p $(PORT)) monitor)

vision-menuconfig: ## Open menuconfig for esp32-vision and save to sdkconfig.defaults
	$(call RUN_IDF, idf.py -C firmware/esp32-vision -B $(BIN_DIR)/esp32-vision menuconfig && idf.py -C firmware/esp32-vision -B $(BIN_DIR)/esp32-vision save-defconfig)

clean: ## Remove all compiled artifacts in ./bin
	rm -rf $(BIN_DIR)
