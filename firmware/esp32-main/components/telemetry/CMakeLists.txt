idf_component_register(
    SRCS "telemetry.c" "command_client.c" "gcode_streamer.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_http_client esp_http_server mbedtls freertos supervisor network_manager printer_interface
)
