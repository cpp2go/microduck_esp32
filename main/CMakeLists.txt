idf_component_register(SRCS "main.cpp"
                       PRIV_REQUIRES duck_policy control cmd_bus cmd_link f405_gateway imu servo_bus sound vision tof voice
                                     skills safety emotion theremin posture shell esp_timer spi_flash
                       INCLUDE_DIRS "")
