#include "esp_event.h"
#include "esp_netif.h"
#include "net.h"
#include "nvs_flash.h"
#include "sensors.h"
#include <stdio.h>

void app_main(void) {
  ESP_ERROR_CHECK(nvs_flash_init());
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  // to be reimplemented once the sensor is connected
  // ESP_ERROR_CHECK(sensors_init());
  ESP_ERROR_CHECK(connect_to_wifi());
  ESP_ERROR_CHECK(webserver_init());
}
