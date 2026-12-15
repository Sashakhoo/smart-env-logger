/*
 * sensors.c - Task 1 (Sensor Reading Task)
 *
 * Reads the DHT22 and the MQ-135 every 2 seconds. I used vTaskDelayUntil
 * instead of a normal delay so the period stays fixed even if a DHT read
 * takes a bit longer.
 *
 * The newest sample goes into g_sample_q (a 1-slot "mailbox", so the cloud
 * task never works on old data) and any alarm changes go to g_alert_q.
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "board_pins.h"
#include "dht22.h"
#include "app_config.h"
#include "sensors.h"

static const char *TAG = "sensors";

#define MQ_ADC_UNIT      ADC_UNIT_1
#define MQ_ADC_CHANNEL   ADC_CHANNEL_4      /* GPIO4 / D2 */
#define MQ_ADC_ATTEN     ADC_ATTEN_DB_12    /* lets us read up to about 3.1 V */
#define MQ_SAMPLES       16                 /* MQ output is noisy, so average a few */
#define MQ_MV_CLEAN      400                /* what my sensor gave in fresh air - recalibrate yours */
#define MQ_MV_DIRTY      2800               /* roughly what I got holding hand sanitiser next to it */
#define AIR_INDEX_MAX    500

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t         s_cali;
static bool                      s_cali_ok;

static void mq135_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = MQ_ADC_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));
    adc_oneshot_chan_cfg_t ch_cfg = { .atten = MQ_ADC_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, MQ_ADC_CHANNEL, &ch_cfg));

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = MQ_ADC_UNIT, .chan = MQ_ADC_CHANNEL,
        .atten = MQ_ADC_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    s_cali_ok = (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) == ESP_OK);
    if (!s_cali_ok) ESP_LOGW(TAG, "ADC calibration unavailable, using raw scale");
}

static int mq135_read_mv(void)
{
    int sum = 0;
    for (int i = 0; i < MQ_SAMPLES; i++) {
        int raw = 0, mv = 0;
        if (adc_oneshot_read(s_adc, MQ_ADC_CHANNEL, &raw) != ESP_OK) continue;
        if (s_cali_ok) adc_cali_raw_to_voltage(s_cali, raw, &mv);
        else           mv = raw * 3100 / 4095;
        sum += mv;
    }
    return sum / MQ_SAMPLES;
}

/* The MQ-135 doesn't give a real ppm without a proper calibration curve,
 * so I just map the voltage onto a 0-500 index (0 = clean, 500 = very bad).
 * Good enough to tell "fresh air" from "something's wrong". If the numbers
 * look off, change MQ_MV_CLEAN and push the new firmware with OTA. */
static int mv_to_air_index(int mv)
{
    if (mv <= MQ_MV_CLEAN) return 0;
    if (mv >= MQ_MV_DIRTY) return AIR_INDEX_MAX;
    return (mv - MQ_MV_CLEAN) * AIR_INDEX_MAX / (MQ_MV_DIRTY - MQ_MV_CLEAN);
}

static void send_alert(alert_type_t type, float value)
{
    alert_t a = { .type = type, .value = value };
    if (xQueueSend(g_alert_q, &a, 0) != pdPASS) ESP_LOGW(TAG, "alert queue full");
}

/* Only send an alert when we *cross* the limit, not every 2 s while we're
 * above it. The hysteresis stops it flapping on/off around the limit. */
static void check_thresholds(const sample_t *s)
{
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    float t_lim = g_state.temp_limit;
    int   a_lim = g_state.air_limit;
    bool  t_on  = g_state.temp_alarm;
    bool  a_on  = g_state.air_alarm;
    xSemaphoreGive(g_state_mutex);

    if (s->dht_ok) {
        if (!t_on && s->temperature_c > t_lim) {
            t_on = true;  send_alert(ALERT_HIGH_TEMP, s->temperature_c);
        } else if (t_on && s->temperature_c < t_lim - HYSTERESIS_TEMP_C) {
            t_on = false; send_alert(ALERT_TEMP_OK, s->temperature_c);
        }
    }
    if (xEventGroupGetBits(g_sys_events) & EVT_MQ_READY) {
        if (!a_on && s->air_index > a_lim) {
            a_on = true;  send_alert(ALERT_POOR_AIR, s->air_index);
        } else if (a_on && s->air_index < a_lim - HYSTERESIS_AIR) {
            a_on = false; send_alert(ALERT_AIR_OK, s->air_index);
        }
    }

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    g_state.temp_alarm = t_on;
    g_state.air_alarm  = a_on;
    xSemaphoreGive(g_state_mutex);
}

static void sensor_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    TickType_t start = last;
    uint32_t n = 0;
    for (;;) {
        sample_t s = { .sample_no = ++n };
        s.dht_ok = (dht22_read(PIN_DHT22, &s.temperature_c, &s.humidity_pct) == ESP_OK);
        if (!s.dht_ok) ESP_LOGW(TAG, "DHT22 read failed");

        s.air_mv    = mq135_read_mv();
        s.air_index = mv_to_air_index(s.air_mv);
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(MQ_WARMUP_MS))
            xEventGroupSetBits(g_sys_events, EVT_MQ_READY);

        ESP_LOGI(TAG, "#%lu T=%.1fC H=%.1f%% AIR=%d (%d mV)",
                 (unsigned long)n, s.temperature_c, s.humidity_pct, s.air_index, s.air_mv);

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        if (s.dht_ok) g_state.last = s;
        else { g_state.last.air_index = s.air_index; g_state.last.air_mv = s.air_mv; }
        xSemaphoreGive(g_state_mutex);

        xQueueOverwrite(g_sample_q, &s);   /* overwrite = cloud task only ever sees the latest reading */
        check_thresholds(&s);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

void sensors_start(void)
{
    mq135_init();
    xTaskCreate(sensor_task, "sensor", STACK_SMALL, NULL, PRIO_SENSOR, NULL);
}
