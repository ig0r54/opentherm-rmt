idf_component_register(
    SRCS
        "opentherm_rmt.c"

    INCLUDE_DIRS
        "include"

    PRIV_INCLUDE_DIRS
        "."

    REQUIRES
        esp_driver_rmt
        esp_timer
        esp_driver_gpio

    PRIV_REQUIRES
        esp_common
)