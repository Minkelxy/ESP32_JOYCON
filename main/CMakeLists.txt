idf_component_register(SRCS "main.c"
                    PRIV_REQUIRES bt nvs_flash mbedtls
                    INCLUDE_DIRS "."
                    REQUIRES driver Blinker)