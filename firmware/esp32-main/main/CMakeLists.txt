idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash supervisor printer_interface network_manager telemetry fault_manager
)
