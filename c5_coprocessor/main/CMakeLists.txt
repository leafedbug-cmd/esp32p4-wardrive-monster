idf_component_register(
    SRCS "c5_coprocessor.c"
    INCLUDE_DIRS "." "../../shared"
    REQUIRES
        esp_wifi
        esp_netif
        esp_event
        nvs_flash
        esp_driver_uart
        esp_driver_gpio
        esp_timer
)
