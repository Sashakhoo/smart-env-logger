/*
 * Smart Environmental Logger
 * OBE/IBM 5043 Advanced Embedded Systems - Project (Sep 2026)
 *
 * XIAO ESP32-C3 + DHT22 + MQ-135 + OLED + buzzer + 2 LEDs, connected to
 * ESP RainMaker. Readings show up in the RainMaker app, the fan can be
 * switched from the app or by voice (Alexa / Google), the phone gets a push
 * when the temperature or air quality goes bad, firmware updates come over
 * the air, and Espressif Insights collects logs and health metrics.
 *
 * This file just sets everything up. The actual work is in the tasks:
 *   sensors.c       Task 1  sensor reading
 *   cloud.c         Task 2  cloud communication
 *                   Task 3  push notifications
 *                   Task 4  voice assistant / app control
 *                   Task 5  OTA updates
 *   connectivity.c          Wi-Fi recovery + buttons
 *   ui.c                    OLED display, buzzer, LEDs
 *
 *   sensor --(g_sample_q)--> cloud ------> RainMaker app / Alexa
 *          --(g_alert_q)---> notify -----> buzzer, LED, push alert
 *   app/voice/BOOT --(g_ctrl_q)--> control --> fan LED
 *   OTA events --(g_ota_q)--> ota --> OLED
 *   Wi-Fi events --(g_sys_events)--> recovery
 */
#include <string.h>
#include "esp_log.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <esp_rmaker_core.h>
#include <app_network.h>
#include <app_insights.h>
#include "app_config.h"
#include "sensors.h"
#include "cloud.h"
#include "connectivity.h"
#include "ui.h"

/* Some ESP32-C3 boards (incl. XIAO) fail the Wi-Fi handshake ("auth -> init
 * 0x200", reason 2) at full transmit power. Capping it at ~10 dBm fixes that.
 * Units are 0.25 dBm, so 40 = 10 dBm. Re-applied every time the station starts. */
#define WIFI_TX_POWER_QDBM   40

static void wifi_tx_power_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_err_t e = esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM);
        ESP_LOGI("main", "Wi-Fi TX power capped at %d dBm (%s)", WIFI_TX_POWER_QDBM / 4, esp_err_to_name(e));
    }
}

static const char *TAG = "main";

QueueHandle_t      g_sample_q;
QueueHandle_t      g_ctrl_q;
QueueHandle_t      g_alert_q;
QueueHandle_t      g_ota_q;
EventGroupHandle_t g_sys_events;
SemaphoreHandle_t  g_state_mutex;
sys_state_t        g_state;

static void create_rtos_objects(void)
{
    g_sample_q    = xQueueCreate(1, sizeof(sample_t));    /* mailbox: newest only */
    g_ctrl_q      = xQueueCreate(8, sizeof(ctrl_cmd_t));
    g_alert_q     = xQueueCreate(8, sizeof(alert_t));
    g_ota_q       = xQueueCreate(8, sizeof(int32_t));
    g_sys_events  = xEventGroupCreate();
    g_state_mutex = xSemaphoreCreateMutex();
    configASSERT(g_sample_q && g_ctrl_q && g_alert_q && g_ota_q && g_sys_events && g_state_mutex);

    memset(&g_state, 0, sizeof(g_state));
    g_state.temp_limit = DEF_TEMP_LIMIT_C;
    g_state.air_limit  = DEF_AIR_LIMIT;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Smart Environmental Logger booting");

    /* NVS holds the Wi-Fi credentials and RainMaker keys. If it's corrupted
     * (e.g. after a partition change) wipe it and start clean. */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    create_rtos_objects();
    ui_init();

    /* Wi-Fi + provisioning first, then the RainMaker node, then Insights.
     * Order matters: RainMaker needs the network stack, Insights needs the node. */
    app_network_init();
    esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_START, wifi_tx_power_handler, NULL);
    cloud_init();
    app_insights_enable();
    esp_rmaker_start();

    connectivity_init();    /* event handlers before Wi-Fi actually starts */
    sensors_start();        /* Task 1 */
    cloud_start_tasks();    /* Tasks 2-5 */
    ui_start();

    /* If the board already has Wi-Fi saved (normal boot / after a power cut)
     * this just connects. If not, it starts BLE provisioning and prints a QR
     * code in the serial monitor - scan it with the RainMaker app. */
    err = app_network_start(POP_TYPE_RANDOM);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "could not start Wi-Fi (%s) - restarting", esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(5000));
        esp_restart();
    }
    esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM);   /* in case STA_START already fired */
    ESP_LOGI(TAG, "all tasks running");
}
