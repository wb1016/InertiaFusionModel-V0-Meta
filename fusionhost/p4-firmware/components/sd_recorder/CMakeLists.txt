idf_component_register(SRCS "sd_recorder.c"
                       INCLUDE_DIRS "."
                       REQUIRES imu42688 fusion freertos fatfs sdmmc
                                 esp_driver_sdmmc esp_timer)
