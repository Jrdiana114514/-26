/*
 *  ======== line8_gpio.c ========
 *  8-channel digital IR line sensor input.
 *
 *  X1..X8 are ordered from physical left to right. Module outputs are
 *  active-low: a low GPIO level means the sensor sees the black line.
 */

#include "include/line8_filter.h"
#include "include/line8_reg.h"

#include "ti_msp_dl_config.h"

#include <stdbool.h>
#include <stdint.h>

void sync_line8_from_device(Line8Reg *r)
{
    static Line8Filter filter;
    uint8_t raw_line_mask = 0U;

    (void)r; /* The project has one global line-sensor shadow register. */

    if (DL_GPIO_readPins(LINE8_LEFT_PORT, LINE8_LEFT_X1_PIN) == 0U) {
        raw_line_mask |= (1U << 0);
    }
    if (DL_GPIO_readPins(LINE8_LEFT_PORT, LINE8_LEFT_X2_PIN) == 0U) {
        raw_line_mask |= (1U << 1);
    }
    if (DL_GPIO_readPins(LINE8_LEFT_PORT, LINE8_LEFT_X3_PIN) == 0U) {
        raw_line_mask |= (1U << 2);
    }
    if (DL_GPIO_readPins(LINE8_LEFT_PORT, LINE8_LEFT_X4_PIN) == 0U) {
        raw_line_mask |= (1U << 3);
    }
    if (DL_GPIO_readPins(LINE8_RIGHT_PORT, LINE8_RIGHT_X5_PIN) == 0U) {
        raw_line_mask |= (1U << 4);
    }
    if (DL_GPIO_readPins(LINE8_RIGHT_PORT, LINE8_RIGHT_X6_PIN) == 0U) {
        raw_line_mask |= (1U << 5);
    }
    if (DL_GPIO_readPins(LINE8_RIGHT_PORT, LINE8_RIGHT_X7_PIN) == 0U) {
        raw_line_mask |= (1U << 6);
    }
    if (DL_GPIO_readPins(LINE8_RIGHT_PORT, LINE8_RIGHT_X8_PIN) == 0U) {
        raw_line_mask |= (1U << 7);
    }

    const uint8_t filtered_line_mask =
        line8_filter_update(&filter, raw_line_mask);

    for (uint8_t i = 0U; i < LINE8_CHANNELS; ++i) {
        const bool sees_black =
            (filtered_line_mask & (uint8_t)(1U << i)) != 0U;
        line8_set_raw(i, sees_black ? 0U : 1U);
    }

    line8_compute_position();
    line8_compute_white_vals();
}
