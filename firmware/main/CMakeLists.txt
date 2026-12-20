idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_simplefoc esp_timer driver picker_motor picker_gripper picker_proto picker_led picker_imu picker_can picker_power picker_ble picker_link nvs_flash
)
