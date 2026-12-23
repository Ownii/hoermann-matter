idf_component_register(SRCS app_main.cpp hcp_transport.cpp log_store.cpp matter_door.cpp ota.cpp
                       PRIV_REQUIRES app_update console core esp_driver_gpio esp_driver_uart esp_http_server esp_timer esp_wifi espcoredump nvs_flash)
