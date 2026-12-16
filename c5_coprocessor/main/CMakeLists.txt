idf_component_register(
    SRCS "c5_coprocessor.c"
    INCLUDE_DIRS "."
    REQUIRES
        bt
        esp_wifi
        esp_event
        nvs_flash
        ieee802154
        esp_driver_uart
        esp_driver_gpio
        esp_timer
)
