#include "esp_log.h"
#include "uart_transport.h"
#include "wifi_transport.h"
#include "microros_node.h"

static const char *TAG = "APP_MAIN";

void app_main(void)
{
    ESP_LOGI("APP_MAIN", "NOXBOT ESP32 START");

    uart_transport_init();
    
    ESP_LOGI("APP_MAIN", "Connecting to WiFi...");
    wifi_transport_init();   // BLOCKS until connected
    
    ESP_LOGI("APP_MAIN", "Connecting to micro-ROS agent...");
    microros_start();        // BLOCKS until agent reachable

    ESP_LOGI("APP_MAIN", "SYSTEM FULLY READY");
}

