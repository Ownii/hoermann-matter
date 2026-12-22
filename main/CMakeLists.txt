idf_component_register(SRCS app_main.cpp hcp_transport.cpp matter_door.cpp
                       PRIV_REQUIRES console core esp_driver_uart esp_timer nvs_flash)
