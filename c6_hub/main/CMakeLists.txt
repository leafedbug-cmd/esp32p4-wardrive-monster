idf_component_register(
    SRCS "c6_hub.c"
    INCLUDE_DIRS "." "../../shared"
    REQUIRES
        esp_wifi
        esp_netif
        esp_event
        nvs_flash
        esp_driver_sdio
        esp_driver_gpio
        esp_timer
        app_update
        bootloader_support
)
