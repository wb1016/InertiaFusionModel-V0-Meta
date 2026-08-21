idf_component_register(SRCS "app_main.c"
                       INCLUDE_DIRS ""
                       REQUIRES imu42688 fusion fusion_link control
                                 esp_driver_gpio esp_timer freertos)
