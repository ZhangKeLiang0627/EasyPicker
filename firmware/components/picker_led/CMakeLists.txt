idf_component_register(
    SRCS "picker_led.cpp"
    INCLUDE_DIRS "include"
    REQUIRES led_strip esp_timer nvs_flash
)
