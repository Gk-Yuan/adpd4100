idf_component_register(SRCS "adpd4100.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_spi esp_driver_gpio freertos)
