#include "graylevel.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

#define SENSOR_GPIO_MASK   (0x1Fu << 18)  /* GP18 through GP22 */
#define EMITTER_GPIO       26u
#define CHARGE_US          12u
#define LOW_CONFIRM_US     10u

/* Sensor order, from the robot's left to its right. */
static const unsigned sensor_pins[GRAY_SENSOR_COUNT] = {22, 21, 20, 19, 18};

void graylevel_init(void)
{
    for (unsigned i = 0; i < GRAY_SENSOR_COUNT; ++i) {
        gpio_init(sensor_pins[i]);
        gpio_disable_pulls(sensor_pins[i]);
        gpio_set_dir(sensor_pins[i], GPIO_IN);
    }
    gpio_init(EMITTER_GPIO);
    gpio_put(EMITTER_GPIO, 1);
    gpio_set_dir(EMITTER_GPIO, GPIO_OUT);
    busy_wait_ms(2);
}

uint32_t graylevel_read_us(uint32_t readings[GRAY_SENSOR_COUNT])
{
    uint32_t first_low_us[GRAY_SENSOR_COUNT] = {0};
    uint32_t low_candidates = 0;
    uint32_t pending = (1u << GRAY_SENSOR_COUNT) - 1u;
    for (unsigned i = 0; i < GRAY_SENSOR_COUNT; ++i)
        readings[i] = GRAY_TIMEOUT_US;

    /* Charge the five RC outputs in parallel. */
    gpio_put_masked(SENSOR_GPIO_MASK, SENSOR_GPIO_MASK);
    gpio_set_dir_out_masked(SENSOR_GPIO_MASK);
    busy_wait_us_32(CHARGE_US);

    /* Keep USB interrupt handlers out of the timing window. */
    const uint32_t irq_state = save_and_disable_interrupts();
    const uint32_t start_us = time_us_32();
    gpio_set_dir_in_masked(SENSOR_GPIO_MASK);
    while (pending != 0u) {
        const uint32_t levels = gpio_get_all();
        const uint32_t elapsed_us = time_us_32() - start_us;
        if (elapsed_us >= GRAY_TIMEOUT_US)
            break;
        for (unsigned i = 0; i < GRAY_SENSOR_COUNT; ++i) {
            const uint32_t sensor_bit = 1u << i;
            if (!(pending & sensor_bit))
                continue;
            if (levels & (1u << sensor_pins[i])) {
                low_candidates &= ~sensor_bit;
            } else if (!(low_candidates & sensor_bit)) {
                first_low_us[i] = elapsed_us;
                low_candidates |= sensor_bit;
            } else if (elapsed_us - first_low_us[i] >= LOW_CONFIRM_US) {
                readings[i] = first_low_us[i];
                pending &= ~sensor_bit;
            }
        }
    }
    restore_interrupts(irq_state);
    return pending;
}
