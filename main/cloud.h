#pragma once
#include "app_config.h"
/* RainMaker node + devices. Call before esp_rmaker_start(). */
void cloud_init(void);
/* Tasks 2-5: cloud reporting, push notifications, voice/app control, OTA */
void cloud_start_tasks(void);
/* used by the local button so the app stays in sync */
void cloud_report_fan(bool on);
