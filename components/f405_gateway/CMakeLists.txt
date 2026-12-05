idf_component_register(
    SRCS "src/f405_proto.c" "src/f405_gateway.c"
    INCLUDE_DIRS "include" "../../common/include"
    REQUIRES servo_bus
    PRIV_REQUIRES driver esp_timer freertos
)
