idf_component_register(
    SRCS "telemetry.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_http_client freertos supervisor network_manager
)
