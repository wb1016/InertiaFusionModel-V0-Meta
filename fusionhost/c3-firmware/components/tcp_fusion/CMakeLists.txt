idf_component_register(SRCS "tcp_fusion.c"
                       INCLUDE_DIRS "."
                                      "${CMAKE_CURRENT_LIST_DIR}/../../../shared"
                       REQUIRES lwip battery ina219 esp_netif esp_timer freertos)
