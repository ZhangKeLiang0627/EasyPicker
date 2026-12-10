idf_component_register(SRCS "picker_power.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_adc)

target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=adc_oneshot_new_unit")
