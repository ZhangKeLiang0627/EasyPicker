idf_component_register(
    SRCS "picker_link.cpp"
    INCLUDE_DIRS "include"
    REQUIRES freertos nvs_flash esp_timer esp_hw_support
)
