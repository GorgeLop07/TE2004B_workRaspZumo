#include "beep.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"

#define BUZZER_GPIO 7

typedef struct { uint16_t hz, ms; } note_t;   /* hz = 0: silence */
static const note_t PATTERNS[][4] = {
    [BEEP_OK]      = { { 2500, 80 } },                                   /* point saved        */
    [BEEP_FAIL]    = { { 400, 400 } },                                   /* no fresh pose      */
    [BEEP_REFUSED] = { { 600, 120 }, { 0, 100 }, { 600, 120 } },         /* start refused      */
    [BEEP_START]   = { { 2000, 60 }, { 0, 40 }, { 3000, 60 } },          /* lap / mode started */
};
static const note_t *pattern;
static int step = -1;
static uint32_t step_end_ms;
static uint slice;

static void tone(uint16_t hz)
{
    if (hz == 0) { pwm_set_gpio_level(BUZZER_GPIO, 0); return; }
    uint32_t wrap = 1000000u / hz - 1;           /* PWM counter at 1 MHz (clkdiv 125) */
    pwm_set_wrap(slice, wrap);
    pwm_set_gpio_level(BUZZER_GPIO, wrap / 2);
}

void beep_init(void)
{
    gpio_set_function(BUZZER_GPIO, GPIO_FUNC_PWM);
    slice = pwm_gpio_to_slice_num(BUZZER_GPIO);
    pwm_set_clkdiv(slice, 125.0f);
    pwm_set_gpio_level(BUZZER_GPIO, 0);
    pwm_set_enabled(slice, true);
}

void beep(beep_pattern_t p)
{
    pattern = PATTERNS[p];
    step = 0;
    step_end_ms = 0;                             /* the next beep_update() starts it */
}

void beep_update(uint32_t now_ms)
{
    if (step < 0) return;
    if (step_end_ms != 0 && (int32_t)(now_ms - step_end_ms) < 0) return;
    if (step >= 4 || pattern[step].ms == 0) { tone(0); step = -1; return; }
    tone(pattern[step].hz);
    step_end_ms = now_ms + pattern[step].ms;
    ++step;
}
