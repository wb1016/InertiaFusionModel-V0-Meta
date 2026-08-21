idf_component_register(SRCS "spi_link.c"
                       INCLUDE_DIRS "."
                                      "${CMAKE_CURRENT_LIST_DIR}/../../../shared"
                       REQUIRES esp_driver_spi battery ina219 tcp_fusion esp_netif freertos)
