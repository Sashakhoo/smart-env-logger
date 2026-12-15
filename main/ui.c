/*
 * ui.c - everything the user sees or hears on the board itself:
 * the OLED, the buzzer, the "fan" LED and the red alarm LED.
 *
 * The OLED is only ever touched by display_task, so it doesn't need its own
 * mutex - other tasks just poke it with a task notification (ui_refresh)
 * and it redraws from g_state. It also redraws once a second anyway so the
 * Wi-Fi / cloud status stays up to date.
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "board_pins.h"
#include "oled.h"
#include "app_config.h"
#include "ui.h"

#define DISPLAY_IDLE_REFRESH_MS   1000

static TaskHandle_t  s_display_task;
static esp_timer_handle_t s_beep_timer;

/* buzzer off is done from an esp_timer callback, so ui_beep() never blocks
 * the task that called it (the notify task can carry on straight away) */
static void beep_off_cb(void *arg) { gpio_set_level(PIN_BUZZER, 0); }

void ui_beep(int ms)
{
    gpio_set_level(PIN_BUZZER, 1);
    esp_timer_stop(s_beep_timer);                 /* restart if already beeping */
    esp_timer_start_once(s_beep_timer, (uint64_t)ms * 1000);
}

void ui_set_fan(bool on)        { gpio_set_level(PIN_FAN, on ? LED_ON : LED_OFF); }
void ui_set_alarm_led(bool on)  { gpio_set_level(PIN_ALARM_LED, on ? LED_ON : LED_OFF); }

void ui_refresh(void)
{
    if (s_display_task) xTaskNotifyGive(s_display_task);
}

static void display_task(void *arg)
{
    char line[OLED_COLS + 1];
    for (;;) {
        /* wake up when someone asks, or once a second regardless */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(DISPLAY_IDLE_REFRESH_MS));

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        sys_state_t st = g_state;                   /* copy, then let go quickly */
        xSemaphoreGive(g_state_mutex);
        EventBits_t ev = xEventGroupGetBits(g_sys_events);

        snprintf(line, sizeof(line), "WiFi:%s Cloud:%s",
                 (ev & EVT_WIFI_UP) ? "OK" : "--", (ev & EVT_CLOUD_UP) ? "OK" : "--");
        oled_print_line(0, line);

        if (st.last.sample_no == 0) {
            oled_print_line(2, "Reading sensors...");
        } else {
            snprintf(line, sizeof(line), "Temp : %.1f C", st.last.temperature_c);
            oled_print_line(2, line);
            snprintf(line, sizeof(line), "Humid: %.1f %%", st.last.humidity_pct);
            oled_print_line(3, line);
            if (ev & EVT_MQ_READY)
                snprintf(line, sizeof(line), "Air  : %d /500", st.last.air_index);
            else
                snprintf(line, sizeof(line), "Air  : warming up");
            oled_print_line(4, line);
        }

        snprintf(line, sizeof(line), "Fan  : %s", st.fan_on ? "ON" : "OFF");
        oled_print_line(5, line);

        if (st.temp_alarm)      oled_print_line(7, "!! HIGH TEMPERATURE");
        else if (st.air_alarm)  oled_print_line(7, "!! POOR AIR QUALITY");
        else if (st.ota_status[0]) oled_print_line(7, st.ota_status);
        else                    oled_print_line(7, "Status: normal");
    }
}

void ui_init(void)
{
    board_output_init(PIN_FAN);
    board_output_init(PIN_ALARM_LED);
    board_output_init(PIN_BUZZER);
    const esp_timer_create_args_t args = { .callback = beep_off_cb, .name = "beep" };
    esp_timer_create(&args, &s_beep_timer);
    oled_init();
    oled_print_line(0, "Smart Env Logger");
    oled_print_line(2, "Starting up...");
}

void ui_start(void)
{
    xTaskCreate(display_task, "display", STACK_SMALL, NULL, PRIO_DISPLAY, &s_display_task);
}
