idf_component_register(
    SRCS "picker_proto.cpp"
    INCLUDE_DIRS "include"
    REQUIRES picker_link picker_gripper picker_led picker_imu picker_can picker_power picker_ble esp_app_format
)
