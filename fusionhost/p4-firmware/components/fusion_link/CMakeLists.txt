# P4 → C3 SPI link (master side). The shared wire protocol header lives in
# ../shared and is exposed to this component's dependents.
idf_component_register(SRCS "fusion_link.c"
                       INCLUDE_DIRS "."
                                      "${CMAKE_CURRENT_LIST_DIR}/../../../shared"
                       REQUIRES fusion esp_driver_spi freertos esp_timer)
