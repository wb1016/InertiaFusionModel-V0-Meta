# INA219 driver: local register-layout header (datasheet-derived
# #defines) + libdriver (MIT, I2C bus glue).  Source layout: include/ is
# the libdriver src/ copy; interface/ is the libdriver function-pointer
# injection layer.
idf_component_register(SRCS "ina219.c"
                       INCLUDE_DIRS "."
                                      "${CMAKE_CURRENT_LIST_DIR}/include"
                                      "${CMAKE_CURRENT_LIST_DIR}/interface"
                       REQUIRES esp_driver_i2c freertos)
