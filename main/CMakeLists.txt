idf_component_register(SRCS "stiffness_main.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_wifi esp_http_server nvs_flash)