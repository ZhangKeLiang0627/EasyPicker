idf_component_register(
    SRCS "picker_encoder.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_simplefoc driver esp_timer esp_rom
)
