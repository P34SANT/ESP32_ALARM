idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_gpio
        esp_driver_spi
        esp_psram
        esp_timer
        esp_hw_support
        espressif__esp32-camera
        espressif__esp_jpeg
)
