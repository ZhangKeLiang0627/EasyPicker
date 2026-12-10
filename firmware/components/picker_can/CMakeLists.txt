idf_component_register(
    SRCS "picker_can.cpp"
    INCLUDE_DIRS "include"
    REQUIRES picker_gripper driver esp_timer
)
