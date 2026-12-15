/*
 * board_pins.h - Pin map for the Smart Environmental Logger
 * Seeed Studio XIAO ESP32-C3
 *
 *  Signal                XIAO  GPIO  Notes
 *  Fan / light actuator  D1    3     LED (or relay/fan driver), 330R to GND
 *  Alarm LED (red)       D3    5     330R to GND
 *  MQ-135 AO             D2    4     ADC1_CH4, through 10k/20k divider (5V -> 3.3V)
 *  OLED SDA / SCL        D4/D5 6/7   SSD1306 128x64 I2C @ 0x3C
 *  Wi-Fi re-handshake    D7    20    push button to GND, internal pull-up
 *  Active buzzer (+)     D6    21    via NPN (2N2222 + 1k base resistor)
 *  DHT22 DATA            D10   10    10k pull-up to 3V3
 *  Local fan toggle      BOOT  9     on-board BOOT button (runtime only)
 */
#pragma once
#include "driver/gpio.h"

#define PIN_FAN          GPIO_NUM_3
#define PIN_ALARM_LED    GPIO_NUM_5
#define PIN_MQ135_ADC    GPIO_NUM_4
#define PIN_I2C_SDA      GPIO_NUM_6
#define PIN_I2C_SCL      GPIO_NUM_7
#define PIN_BTN_WIFI     GPIO_NUM_20
#define PIN_BUZZER       GPIO_NUM_21
#define PIN_DHT22        GPIO_NUM_10
#define PIN_BTN_LOCAL    GPIO_NUM_9

#define LED_ON           1
#define LED_OFF          0
#define SW_PRESSED       0
#define DEBOUNCE_MS      50

void board_output_init(gpio_num_t pin);
void board_button_init(gpio_num_t pin, gpio_isr_t isr, void *arg);
