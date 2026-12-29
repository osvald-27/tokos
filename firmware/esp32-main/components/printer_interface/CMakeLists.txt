idf_component_register(
    SRCS "printer_interface.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_driver_gpio freertos esp_timer supervisor
)
