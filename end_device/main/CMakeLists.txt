idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        openthread
        esp_netif
        esp_event
        nvs_flash
        esp_timer
        vfs
        driver
)
