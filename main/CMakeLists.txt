list(APPEND SOURCES main.c config.c tcp.c)

list(APPEND REQUIRES esp_driver_uart esp_driver_gpio esp_wifi esp_netif esp_event nvs_flash lwip)

idf_component_register(
    SRCS ${SOURCES}
    INCLUDE_DIRS "."
    REQUIRES ${REQUIRES}
)