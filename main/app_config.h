/*
 * app_config.h
 * All the shared stuff lives here - timings, alarm limits, task priorities,
 * the data structs and the queues/event group every module uses.
 * If you want to tweak the project, this is usually the only file to touch.
 *
 * OBE/IBM 5043 AES Project, Sep 2026 - Smart Environmental Logger
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

/* ---------- Timing ---------- */
#define SENSOR_PERIOD_MS        2000    /* DHT22 can't be read faster than every 2 s */
#define CLOUD_REPORT_MIN_MS     30000   /* RainMaker limits MQTT messages - report every 30 s, only what changed */
#define ALERT_COOLDOWN_MS       60000   /* so my phone doesn't get 30 pushes in a row */
#define BUZZER_ALERT_MS         1500
#define MQ_WARMUP_MS            60000   /* MQ-135 reads rubbish until the heater warms up */
#define LONG_PRESS_MS           5000    /* hold Wi-Fi button 5 s = forget Wi-Fi */

/* Default alarm limits - both can be changed later from the RainMaker app */
#define DEF_TEMP_LIMIT_C        35.0f
#define DEF_AIR_LIMIT           300     /* our own 0-500 scale, see sensors.c */
#define HYSTERESIS_TEMP_C       1.0f
#define HYSTERESIS_AIR          20

/* ---------- Task priorities / stacks ---------- */
#define PRIO_CONNECTIVITY       6
#define PRIO_BUTTON             6
#define PRIO_CONTROL            5       /* commands should feel instant */
#define PRIO_NOTIFY             4
#define PRIO_SENSOR             4
#define PRIO_CLOUD              3
#define PRIO_OTA                3
#define PRIO_DISPLAY            2
#define STACK_SMALL             3072
#define STACK_LARGE             6144

/* ---------- Data ---------- */
typedef struct {
    float    temperature_c;
    float    humidity_pct;
    int      air_index;         /* 0 (clean) .. 500 (very poor) */
    int      air_mv;            /* raw ADC millivolts           */
    bool     dht_ok;
    uint32_t sample_no;
} sample_t;

typedef enum { CMD_FAN, CMD_BUZZER_TEST, CMD_TEMP_LIMIT, CMD_AIR_LIMIT, CMD_ALARM_MUTE } cmd_type_t;
typedef enum { SRC_CLOUD, SRC_LOCAL_BUTTON } cmd_src_t;

typedef struct {
    cmd_type_t type;
    cmd_src_t  src;
    float      value;
} ctrl_cmd_t;

typedef enum { ALERT_HIGH_TEMP, ALERT_POOR_AIR, ALERT_TEMP_OK, ALERT_AIR_OK } alert_type_t;
typedef struct { alert_type_t type; float value; } alert_t;

/* bits in g_sys_events */
#define EVT_WIFI_UP         (1 << 0)
#define EVT_WIFI_DOWN       (1 << 1)
#define EVT_CLOUD_UP        (1 << 2)
#define EVT_REHANDSHAKE     (1 << 3)
#define EVT_REPROVISION     (1 << 4)
#define EVT_MQ_READY        (1 << 5)

/* RTOS objects - all created in main.c before any task starts */
extern QueueHandle_t      g_sample_q;   /* sensor -> cloud (mailbox, len 1)  */
extern QueueHandle_t      g_ctrl_q;     /* app/voice/button -> control task  */
extern QueueHandle_t      g_alert_q;    /* sensor -> notification task       */
extern QueueHandle_t      g_ota_q;      /* OTA events -> OTA task            */
extern EventGroupHandle_t g_sys_events;
extern SemaphoreHandle_t  g_state_mutex;

/* Current state of the whole system. Several tasks read/write this,
 * so always take g_state_mutex first. */
typedef struct {
    sample_t last;
    bool     fan_on;
    bool     alarm_muted;
    bool     temp_alarm;
    bool     air_alarm;
    float    temp_limit;
    int      air_limit;
    char     ota_status[22];
} sys_state_t;
extern sys_state_t g_state;
