idf_component_register(SRCS "fusion_engine.c" "nn_model_stub.c" "vqf_wrapper.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES imu42688 vqf freertos esp_timer)
