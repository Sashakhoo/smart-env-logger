/* board_io.c - small GPIO helpers shared by all questions */
#include "board_pins.h"

static bool s_isr_service_installed = false;

void board_output_init(gpio_num_t pin)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_level(pin, 0);
}

void board_button_init(gpio_num_t pin, gpio_isr_t isr, void *arg)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = isr ? GPIO_INTR_ANYEDGE : GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    if (isr) {
        if (!s_isr_service_installed) {
            gpio_install_isr_service(0);
            s_isr_service_installed = true;
        }
        gpio_isr_handler_add(pin, isr, arg);
    }
}
