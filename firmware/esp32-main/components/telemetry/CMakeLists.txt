idf_component_register(
    SRCS "telemetry.c" "command_client.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_http_client mbedtls freertos supervisor network_manager printer_interface
)
