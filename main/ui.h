#pragma once
#include <stdbool.h>
/* OLED, buzzer and LEDs */
void ui_init(void);
void ui_start(void);
void ui_beep(int ms);
void ui_set_fan(bool on);
void ui_set_alarm_led(bool on);
void ui_refresh(void);   /* ask the display task to redraw */
