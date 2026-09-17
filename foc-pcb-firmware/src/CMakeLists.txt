idf_component_register(SRCS "main_foc_full.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_http_server esp_wifi esp_netif nvs_flash esp_event)

