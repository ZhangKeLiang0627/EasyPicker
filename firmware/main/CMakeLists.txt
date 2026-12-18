idf_component_register(
    SRCS "main.cpp" "mt6816_sensor.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_simplefoc esp_timer driver picker_link picker_gripper picker_proto picker_led picker_imu picker_can picker_power picker_ble nvs_flash
)
