idf_component_register(
    SRCS "picker_motor.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_simplefoc picker_encoder picker_gripper picker_link picker_led picker_power nvs_flash esp_timer driver esp_adc soc esp_rom
)
