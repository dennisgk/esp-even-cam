idf_component_register(
  SRCS "main.cpp" "g1_glasses.cpp"
  INCLUDE_DIRS "."
  REQUIRES nvs_flash bt esp_wifi esp_netif esp_event esp_http_client esp-tls esp_timer driver json mbedtls fatfs sdmmc esp_psram
)
