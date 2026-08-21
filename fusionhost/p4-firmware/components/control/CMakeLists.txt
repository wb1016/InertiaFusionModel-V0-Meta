idf_component_register(SRCS "control.c"
                       INCLUDE_DIRS "."
                       REQUIRES fusion fusion_link imu42688 sd_recorder
                                 freertos vqf)
