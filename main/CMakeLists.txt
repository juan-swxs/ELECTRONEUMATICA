idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver json nvs_flash bt esp_adc)
