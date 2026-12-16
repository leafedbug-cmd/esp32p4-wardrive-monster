idf_component_register(
    SRCS "screen_test.c"
    INCLUDE_DIRS "." "../../main"
    REQUIRES
        esp_driver_spi
        esp_driver_i2c
        esp_driver_gpio
        esp_lcd
        esp_timer
)
