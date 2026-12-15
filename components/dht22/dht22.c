/* dht22.c - DHT22 single-wire protocol
 * Host: pull low >= 1 ms, release. Sensor: 80 us low, 80 us high, then
 * 40 bits; each bit = 50 us low + high pulse (26-28 us = 0, 70 us = 1). */
#include "dht22.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"

#define DHT_START_LOW_US   1200
#define DHT_TIMEOUT_US     120
#define DHT_BIT1_THRESH_US 40

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* Wait while the line equals 'level'; return elapsed us or -1 on timeout */
static int wait_while(gpio_num_t pin, int level, int timeout_us)
{
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(pin) == level) {
        if (esp_timer_get_time() - start > timeout_us) return -1;
    }
    return (int)(esp_timer_get_time() - start);
}

esp_err_t dht22_read(gpio_num_t pin, float *temperature, float *humidity)
{
    uint8_t data[5] = {0};
    esp_err_t err = ESP_OK;

    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    gpio_set_level(pin, 0);                 /* start signal */
    esp_rom_delay_us(DHT_START_LOW_US);

    portENTER_CRITICAL(&s_mux);             /* timing-critical, ~5 ms */
    gpio_set_level(pin, 1);                 /* release the bus */
    if (wait_while(pin, 1, DHT_TIMEOUT_US) < 0 ||   /* sensor pulls low  */
        wait_while(pin, 0, DHT_TIMEOUT_US) < 0 ||   /* 80 us low         */
        wait_while(pin, 1, DHT_TIMEOUT_US) < 0) {   /* 80 us high        */
        err = ESP_ERR_TIMEOUT;
    } else {
        for (int i = 0; i < 40; i++) {
            if (wait_while(pin, 0, DHT_TIMEOUT_US) < 0) { err = ESP_ERR_TIMEOUT; break; }
            int high_us = wait_while(pin, 1, DHT_TIMEOUT_US);
            if (high_us < 0) { err = ESP_ERR_TIMEOUT; break; }
            data[i / 8] <<= 1;
            if (high_us > DHT_BIT1_THRESH_US) data[i / 8] |= 1;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    if (err != ESP_OK) return err;

    if (((data[0] + data[1] + data[2] + data[3]) & 0xFF) != data[4])
        return ESP_ERR_INVALID_CRC;

    *humidity = ((data[0] << 8) | data[1]) / 10.0f;
    float t = (((data[2] & 0x7F) << 8) | data[3]) / 10.0f;
    *temperature = (data[2] & 0x80) ? -t : t;
    return ESP_OK;
}
