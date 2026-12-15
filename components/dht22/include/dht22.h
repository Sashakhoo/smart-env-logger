/* dht22.h - bit-banged DHT22 / AM2302 driver (read at most every 2 s) */
#pragma once
#include "driver/gpio.h"
#include "esp_err.h"

/* Returns ESP_OK and fills temperature (deg C) and humidity (%RH),
 * ESP_ERR_TIMEOUT if the sensor did not answer, ESP_ERR_INVALID_CRC
 * on checksum error. */
esp_err_t dht22_read(gpio_num_t pin, float *temperature, float *humidity);
