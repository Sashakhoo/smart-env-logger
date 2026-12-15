/*
 * cloud.c - all the ESP RainMaker side of things.
 *
 *   Task 2  cloud_task    : sends sensor readings to RainMaker
 *   Task 3  notify_task   : local alarm + push notifications
 *   Task 4  control_task  : handles commands from the app / Alexa / Google
 *                           (and from the BOOT button on the board)
 *   Task 5  ota_task      : shows OTA progress on the OLED
 *
 * Voice control note: there's no special "voice" API on the device side.
 * Once the RainMaker account is linked in the Alexa / Google Home app, the
 * standard device types (temperature sensor, fan, switch) show up there,
 * and a voice command arrives here exactly like a tap in the RainMaker app -
 * through write_cb(). That's why Task 4 handles both.
 */
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include <esp_rmaker_core.h>
#include <esp_rmaker_standard_types.h>
#include <esp_rmaker_standard_params.h>
#include <esp_rmaker_standard_devices.h>
#include <esp_rmaker_ota.h>
#include <esp_rmaker_schedule.h>
#include <esp_rmaker_utils.h>
#include <esp_rmaker_common_events.h>
#include "app_config.h"
#include "cloud.h"
#include "ui.h"

static const char *TAG = "cloud";

/* names shown in the RainMaker app (and what you say to Alexa) */
#define DEV_TEMP        "Temperature"
#define DEV_AIR         "Air Quality"
#define DEV_FAN         "Fan"
#define DEV_ALARM       "Alarm"
#define P_HUMIDITY      "Humidity"
#define P_TEMP_LIMIT    "High Temp Limit"
#define P_AIR_INDEX     "Air Index"
#define P_AIR_LIMIT     "Air Limit"

static esp_rmaker_device_t *s_temp_dev, *s_air_dev, *s_fan_dev, *s_alarm_dev;
static esp_rmaker_param_t  *s_p_temp, *s_p_hum, *s_p_air, *s_p_fan_power;

/* ---------------------------------------------------------------------------
 * write_cb - called by RainMaker when something is changed from the app,
 * a voice assistant, a schedule or a scene. We don't do the actual work
 * here (this runs in RainMaker's own task) - just turn it into a ctrl_cmd_t
 * and queue it for control_task.
 * ------------------------------------------------------------------------- */
static esp_err_t write_cb(const esp_rmaker_device_t *device, const esp_rmaker_param_t *param,
                          const esp_rmaker_param_val_t val, void *priv, esp_rmaker_write_ctx_t *ctx)
{
    const char *dev = esp_rmaker_device_get_name(device);
    const char *p   = esp_rmaker_param_get_name(param);
    ESP_LOGI(TAG, "write from %s: %s.%s", esp_rmaker_device_cb_src_to_str(ctx->src), dev, p);

    ctrl_cmd_t cmd = { .src = SRC_CLOUD };
    if (!strcmp(dev, DEV_FAN) && !strcmp(p, ESP_RMAKER_DEF_POWER_NAME)) {
        cmd.type = CMD_FAN;        cmd.value = val.val.b;
    } else if (!strcmp(dev, DEV_ALARM) && !strcmp(p, ESP_RMAKER_DEF_POWER_NAME)) {
        cmd.type = CMD_ALARM_MUTE; cmd.value = !val.val.b;   /* alarm "off" = muted */
    } else if (!strcmp(p, P_TEMP_LIMIT)) {
        cmd.type = CMD_TEMP_LIMIT; cmd.value = val.val.f;
    } else if (!strcmp(p, P_AIR_LIMIT)) {
        cmd.type = CMD_AIR_LIMIT;  cmd.value = val.val.i;
    } else {
        return ESP_OK;             /* e.g. the Name param - nothing to do */
    }
    if (xQueueSend(g_ctrl_q, &cmd, 0) != pdPASS) {
        ESP_LOGW(TAG, "control queue full, command dropped");
        return ESP_FAIL;
    }
    esp_rmaker_param_update(param, val);   /* reflect it back in the app */
    return ESP_OK;
}

/* RainMaker / OTA events -> event group + OTA queue */
static void rmaker_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == RMAKER_COMMON_EVENT) {
        if (id == RMAKER_MQTT_EVENT_CONNECTED) {
            ESP_LOGI(TAG, "connected to RainMaker cloud");
            xEventGroupSetBits(g_sys_events, EVT_CLOUD_UP);
        } else if (id == RMAKER_MQTT_EVENT_DISCONNECTED) {
            ESP_LOGW(TAG, "lost RainMaker connection");
            xEventGroupClearBits(g_sys_events, EVT_CLOUD_UP);
        }
        ui_refresh();
    } else if (base == RMAKER_OTA_EVENT) {
        int32_t ev = id;
        xQueueSend(g_ota_q, &ev, 0);
    }
}

void cloud_init(void)
{
    esp_rmaker_config_t cfg = { .enable_time_sync = false };
    esp_rmaker_node_t *node = esp_rmaker_node_init(&cfg, "Smart Env Logger", "Environmental Logger");
    if (!node) {
        ESP_LOGE(TAG, "RainMaker node init failed - is the device claimed?");
        abort();
    }

    /* Temperature sensor (+ humidity and the adjustable alarm limit) */
    s_temp_dev = esp_rmaker_temp_sensor_device_create(DEV_TEMP, NULL, 0);
    s_p_temp = esp_rmaker_device_get_param_by_type(s_temp_dev, ESP_RMAKER_PARAM_TEMPERATURE);
    s_p_hum = esp_rmaker_param_create(P_HUMIDITY, "esp.param.humidity", esp_rmaker_float(0), PROP_FLAG_READ);
    esp_rmaker_param_add_ui_type(s_p_hum, ESP_RMAKER_UI_TEXT);
    esp_rmaker_device_add_param(s_temp_dev, s_p_hum);
    esp_rmaker_param_t *tlim = esp_rmaker_param_create(P_TEMP_LIMIT, "esp.param.temp-limit",
                              esp_rmaker_float(DEF_TEMP_LIMIT_C), PROP_FLAG_READ | PROP_FLAG_WRITE | PROP_FLAG_PERSIST);
    esp_rmaker_param_add_ui_type(tlim, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(tlim, esp_rmaker_float(25), esp_rmaker_float(60), esp_rmaker_float(0.5));
    esp_rmaker_device_add_param(s_temp_dev, tlim);
    esp_rmaker_device_add_cb(s_temp_dev, write_cb, NULL);

    /* Air quality (no standard type for this one, so it's a custom device) */
    s_air_dev = esp_rmaker_device_create(DEV_AIR, "esp.device.air-quality", NULL);
    esp_rmaker_device_add_param(s_air_dev, esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, DEV_AIR));
    s_p_air = esp_rmaker_param_create(P_AIR_INDEX, "esp.param.air-index", esp_rmaker_int(0), PROP_FLAG_READ);
    esp_rmaker_param_add_ui_type(s_p_air, ESP_RMAKER_UI_TEXT);
    esp_rmaker_device_add_param(s_air_dev, s_p_air);
    esp_rmaker_device_assign_primary_param(s_air_dev, s_p_air);
    esp_rmaker_param_t *alim = esp_rmaker_param_create(P_AIR_LIMIT, "esp.param.air-limit",
                              esp_rmaker_int(DEF_AIR_LIMIT), PROP_FLAG_READ | PROP_FLAG_WRITE | PROP_FLAG_PERSIST);
    esp_rmaker_param_add_ui_type(alim, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(alim, esp_rmaker_int(50), esp_rmaker_int(500), esp_rmaker_int(10));
    esp_rmaker_device_add_param(s_air_dev, alim);
    esp_rmaker_device_add_cb(s_air_dev, write_cb, NULL);

    /* Fan - a standard fan, so "Alexa, turn on the fan" just works */
    s_fan_dev = esp_rmaker_fan_device_create(DEV_FAN, NULL, false);
    s_p_fan_power = esp_rmaker_device_get_param_by_type(s_fan_dev, ESP_RMAKER_PARAM_POWER);
    esp_rmaker_device_add_cb(s_fan_dev, write_cb, NULL);

    /* Alarm on/off switch - turning it off mutes the buzzer */
    s_alarm_dev = esp_rmaker_switch_device_create(DEV_ALARM, NULL, true);
    esp_rmaker_device_add_cb(s_alarm_dev, write_cb, NULL);

    esp_rmaker_node_add_device(node, s_temp_dev);
    esp_rmaker_node_add_device(node, s_air_dev);
    esp_rmaker_node_add_device(node, s_fan_dev);
    esp_rmaker_node_add_device(node, s_alarm_dev);

    esp_rmaker_ota_enable_default();     /* OTA from the RainMaker dashboard */
    esp_rmaker_timezone_service_enable();
    esp_rmaker_schedule_enable();        /* bonus: fan schedules from the app */

    esp_event_handler_register(RMAKER_COMMON_EVENT, ESP_EVENT_ANY_ID, rmaker_event_handler, NULL);
    esp_event_handler_register(RMAKER_OTA_EVENT, ESP_EVENT_ANY_ID, rmaker_event_handler, NULL);
}

void cloud_report_fan(bool on)
{
    if (xEventGroupGetBits(g_sys_events) & EVT_CLOUD_UP)
        esp_rmaker_param_update_and_report(s_p_fan_power, esp_rmaker_bool(on));
}

/* ---------------- Task 2: Cloud Communication ---------------- */
static void cloud_task(void *arg)
{
    sample_t s;
    TickType_t last_sent = 0;
    for (;;) {
        /* block until the sensor task has something new (no polling) */
        xQueueReceive(g_sample_q, &s, portMAX_DELAY);
        ui_refresh();

        /* if the cloud is down just wait for it - the readings keep coming
         * into the mailbox, and we send the newest one once it's back */
        xEventGroupWaitBits(g_sys_events, EVT_CLOUD_UP, pdFALSE, pdTRUE, portMAX_DELAY);
        if (last_sent && xTaskGetTickCount() - last_sent < pdMS_TO_TICKS(CLOUD_REPORT_MIN_MS)) continue;
        last_sent = xTaskGetTickCount();

        /* only send what actually changed - RainMaker has an MQTT budget and
         * drops messages ("Out of MQTT Budget") if we report too much */
        static float last_t = -100, last_h = -100;
        static int   last_a = -100;
        if (s.dht_ok && fabsf(s.temperature_c - last_t) >= 0.3f) {
            esp_rmaker_param_update_and_report(s_p_temp, esp_rmaker_float(s.temperature_c));
            last_t = s.temperature_c;
        }
        if (s.dht_ok && fabsf(s.humidity_pct - last_h) >= 1.0f) {
            esp_rmaker_param_update_and_report(s_p_hum, esp_rmaker_float(s.humidity_pct));
            last_h = s.humidity_pct;
        }
        if ((xEventGroupGetBits(g_sys_events) & EVT_MQ_READY) && abs(s.air_index - last_a) >= 5) {
            esp_rmaker_param_update_and_report(s_p_air, esp_rmaker_int(s.air_index));
            last_a = s.air_index;
        }
        ESP_LOGI(TAG, "reported sample #%lu", (unsigned long)s.sample_no);
    }
}

/* ---------------- Task 3: Push Notifications ---------------- */
static void notify_task(void *arg)
{
    alert_t a;
    TickType_t last_push[4] = {0};
    char msg[96];
    for (;;) {
        xQueueReceive(g_alert_q, &a, portMAX_DELAY);

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        bool muted = g_state.alarm_muted;
        bool any_alarm = g_state.temp_alarm || g_state.air_alarm;
        xSemaphoreGive(g_state_mutex);

        switch (a.type) {
        case ALERT_HIGH_TEMP:
            snprintf(msg, sizeof(msg), "Warning! High Temperature Detected: %.1f\xC2\xB0""C", a.value); break;
        case ALERT_POOR_AIR:
            snprintf(msg, sizeof(msg), "Warning! Poor Air Quality Detected: %d/500", (int)a.value); break;
        case ALERT_TEMP_OK:
            snprintf(msg, sizeof(msg), "Temperature back to normal: %.1f\xC2\xB0""C", a.value); break;
        case ALERT_AIR_OK:
            snprintf(msg, sizeof(msg), "Air quality back to normal: %d/500", (int)a.value); break;
        }
        ESP_LOGW(TAG, "%s", msg);

        /* local side first - works even with no Wi-Fi at all */
        ui_set_alarm_led(any_alarm);
        if (!muted && (a.type == ALERT_HIGH_TEMP || a.type == ALERT_POOR_AIR)) ui_beep(BUZZER_ALERT_MS);
        ui_refresh();

        /* then the phone notification, with a cooldown per alert type */
        TickType_t now = xTaskGetTickCount();
        bool cooled_down = last_push[a.type] == 0 || now - last_push[a.type] > pdMS_TO_TICKS(ALERT_COOLDOWN_MS);
        if ((xEventGroupGetBits(g_sys_events) & EVT_CLOUD_UP) && cooled_down) {
            esp_rmaker_raise_alert(msg);
            last_push[a.type] = now;
        }
    }
}

/* ---------------- Task 4: Voice Assistant / App Control ---------------- */
static void control_task(void *arg)
{
    ctrl_cmd_t c;
    for (;;) {
        xQueueReceive(g_ctrl_q, &c, portMAX_DELAY);
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        switch (c.type) {
        case CMD_FAN:
            g_state.fan_on = (c.value != 0);
            ui_set_fan(g_state.fan_on);
            ESP_LOGI(TAG, "fan %s (%s)", g_state.fan_on ? "ON" : "OFF",
                     c.src == SRC_CLOUD ? "app/voice" : "button");
            break;
        case CMD_ALARM_MUTE:
            g_state.alarm_muted = (c.value != 0);
            break;
        case CMD_TEMP_LIMIT:
            g_state.temp_limit = c.value;
            ESP_LOGI(TAG, "new temp limit %.1f C", c.value);
            break;
        case CMD_AIR_LIMIT:
            g_state.air_limit = (int)c.value;
            ESP_LOGI(TAG, "new air limit %d", (int)c.value);
            break;
        case CMD_BUZZER_TEST:
            ui_beep(200);
            break;
        }
        bool fan = g_state.fan_on;
        xSemaphoreGive(g_state_mutex);

        /* the app already knows about app/voice changes, but a press of the
         * BOOT button has to be reported so the app doesn't show old state */
        if (c.type == CMD_FAN && c.src == SRC_LOCAL_BUTTON) cloud_report_fan(fan);
        ui_refresh();
    }
}

/* ---------------- Task 5: OTA Update ---------------- */
static void ota_task(void *arg)
{
    int32_t ev;
    for (;;) {
        xQueueReceive(g_ota_q, &ev, portMAX_DELAY);
        const char *txt = "";
        switch (ev) {
        case RMAKER_OTA_EVENT_STARTING:       txt = "OTA: starting...";    ui_beep(100); break;
        case RMAKER_OTA_EVENT_IN_PROGRESS:    txt = "OTA: downloading";    break;
        case RMAKER_OTA_EVENT_SUCCESSFUL:     txt = "OTA: done, reboot";   ui_beep(400); break;
        case RMAKER_OTA_EVENT_FAILED:         txt = "OTA: failed";         break;
        case RMAKER_OTA_EVENT_REJECTED:       txt = "OTA: rejected";       break;
        case RMAKER_OTA_EVENT_DELAYED:        txt = "OTA: delayed";        break;
        case RMAKER_OTA_EVENT_REQ_FOR_REBOOT: txt = "OTA: rebooting...";   break;
        default: continue;
        }
        ESP_LOGI(TAG, "%s", txt);
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        strlcpy(g_state.ota_status, txt, sizeof(g_state.ota_status));
        xSemaphoreGive(g_state_mutex);
        ui_refresh();
    }
}

void cloud_start_tasks(void)
{
    xTaskCreate(cloud_task,   "cloud",   STACK_LARGE, NULL, PRIO_CLOUD,   NULL);
    xTaskCreate(notify_task,  "notify",  STACK_LARGE, NULL, PRIO_NOTIFY,  NULL);
    xTaskCreate(control_task, "control", STACK_SMALL, NULL, PRIO_CONTROL, NULL);
    xTaskCreate(ota_task,     "ota",     STACK_SMALL, NULL, PRIO_OTA,     NULL);
}
