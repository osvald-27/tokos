idf_component_register(
    SRCS "fault_manager.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_http_client freertos esp_timer supervisor printer_interface network_manager
)
