set(COMPONENT_SRCS "GroundStationLink.c")
set(COMPONENT_ADD_INCLUDEDIRS ".")
idf_component_register(
    SRCS ${COMPONENT_SRCS}
    INCLUDE_DIRS ${COMPONENT_ADD_INCLUDEDIRS}
    REQUIRES esp_wifi esp_event esp_netif nvs_flash lwip esp_driver_uart esp_driver_gpio
)
