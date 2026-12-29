idf_component_register(
    SRCS "shape_evaluator.c" "vision_link.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_driver_gpio freertos esp_timer camera_driver image_capture
)
