idf_component_register(
    SRCS "node5_main.c"
    INCLUDE_DIRS "." "../../shared"
    REQUIRES
        bt
        esp_wifi
        esp_netif
        esp_event
        nvs_flash
        esp_driver_gpio
        esp_timer
)
