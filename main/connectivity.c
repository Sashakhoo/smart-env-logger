/*
 * connectivity.c - Wi-Fi recovery + the two buttons
 *
 * The brief wants the board to come back by itself after a power cut or a
 * router reboot, and a physical button to force a re-handshake. All of it is
 * event-driven: Wi-Fi events set bits in g_sys_events, and recovery_task
 * waits on those bits. Nothing here ever sits in a blocking delay, so the
 * sensor / cloud / alarm tasks keep running while Wi-Fi is being fixed.
 *
 *   Wi-Fi button (D7), short press  -> drop and redo the Wi-Fi handshake
 *   Wi-Fi button (D7), hold 5 s     -> forget Wi-Fi and go back to
 *                                      provisioning (for a new hotspot)
 *   BOOT button (on-board)          -> toggle the fan locally
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include <esp_rmaker_utils.h>
#include "board_pins.h"
#include "app_config.h"
#include "connectivity.h"
#include "ui.h"

static const char *TAG = "conn";

#define RETRY_MIN_MS     1000      /* first retry after 1 s ...          */
#define RETRY_MAX_MS     30000     /* ... doubling up to 30 s            */
#define BTN_NOTIFY_WIFI  (1 << 0)
#define BTN_NOTIFY_LOCAL (1 << 1)

static TaskHandle_t s_button_task;
/* Don't start "recovering" until we've been online once - before that,
 * app_network is busy with provisioning and we'd only get in its way. */
static volatile bool s_was_online;

/* ---- Wi-Fi / IP events: only flip bits, the task does the work ---- */
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(g_sys_events, EVT_WIFI_UP | EVT_CLOUD_UP);
        if (s_was_online) xEventGroupSetBits(g_sys_events, EVT_WIFI_DOWN);
        ui_refresh();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ESP_LOGI(TAG, "got IP - Wi-Fi is up");
        s_was_online = true;
        xEventGroupClearBits(g_sys_events, EVT_WIFI_DOWN);
        xEventGroupSetBits(g_sys_events, EVT_WIFI_UP);
        ui_refresh();
    }
}

static void recovery_task(void *arg)
{
    uint32_t backoff = RETRY_MIN_MS;
    for (;;) {
        EventBits_t b = xEventGroupWaitBits(g_sys_events,
                            EVT_WIFI_DOWN | EVT_REHANDSHAKE | EVT_REPROVISION,
                            pdFALSE, pdFALSE, portMAX_DELAY);

        if (b & EVT_REPROVISION) {
            ESP_LOGW(TAG, "button held - clearing Wi-Fi and restarting provisioning");
            ui_beep(800);
            esp_rmaker_wifi_reset(0, 2);          /* reboots into provisioning mode */
            xEventGroupClearBits(g_sys_events, EVT_REPROVISION);
            continue;
        }
        if (b & EVT_REHANDSHAKE) {
            xEventGroupClearBits(g_sys_events, EVT_REHANDSHAKE);
            ESP_LOGI(TAG, "manual re-handshake requested");
            ui_beep(100);
            backoff = RETRY_MIN_MS;
            esp_wifi_disconnect();                /* -> DISCONNECTED event -> retry below */
            continue;
        }

        /* Wi-Fi is down: try again, then wait. The wait is on the event group
         * with a timeout, so if Wi-Fi comes back (or the button is pressed)
         * we wake straight away instead of sleeping through it. */
        ESP_LOGW(TAG, "Wi-Fi down, reconnecting (next try in %lu ms)", (unsigned long)backoff);
        esp_wifi_connect();
        EventBits_t r = xEventGroupWaitBits(g_sys_events, EVT_WIFI_UP | EVT_REHANDSHAKE | EVT_REPROVISION,
                                            pdFALSE, pdFALSE, pdMS_TO_TICKS(backoff));
        if (r & EVT_WIFI_UP) backoff = RETRY_MIN_MS;
        else if (backoff < RETRY_MAX_MS) backoff *= 2;
    }
}

/* ---- Buttons ---- */
static void IRAM_ATTR button_isr(void *arg)
{
    BaseType_t hp = pdFALSE;
    xTaskNotifyFromISR(s_button_task, (uint32_t)arg, eSetBits, &hp);
    portYIELD_FROM_ISR(hp);
}

static void button_task(void *arg)
{
    int64_t wifi_pressed_at = 0;
    for (;;) {
        uint32_t which = 0;
        xTaskNotifyWait(0, UINT32_MAX, &which, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));    /* let the contacts settle */

        if (which & BTN_NOTIFY_WIFI) {
            bool down = gpio_get_level(PIN_BTN_WIFI) == SW_PRESSED;
            if (down && wifi_pressed_at == 0) {
                wifi_pressed_at = esp_timer_get_time();
            } else if (!down && wifi_pressed_at) {
                int64_t held_ms = (esp_timer_get_time() - wifi_pressed_at) / 1000;
                wifi_pressed_at = 0;
                xEventGroupSetBits(g_sys_events, held_ms >= LONG_PRESS_MS ? EVT_REPROVISION : EVT_REHANDSHAKE);
            }
        }
        if ((which & BTN_NOTIFY_LOCAL) && gpio_get_level(PIN_BTN_LOCAL) == SW_PRESSED) {
            xSemaphoreTake(g_state_mutex, portMAX_DELAY);
            bool fan = g_state.fan_on;
            xSemaphoreGive(g_state_mutex);
            ctrl_cmd_t c = { .type = CMD_FAN, .src = SRC_LOCAL_BUTTON, .value = !fan };
            xQueueSend(g_ctrl_q, &c, 0);
        }
    }
}

void connectivity_init(void)
{
    esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL);

    xTaskCreate(button_task, "buttons", STACK_SMALL, NULL, PRIO_BUTTON, &s_button_task);
    xTaskCreate(recovery_task, "wifi_recovery", STACK_SMALL, NULL, PRIO_CONNECTIVITY, NULL);

    board_button_init(PIN_BTN_WIFI,  button_isr, (void *)BTN_NOTIFY_WIFI);   /* both edges */
    board_button_init(PIN_BTN_LOCAL, button_isr, (void *)BTN_NOTIFY_LOCAL);
}
