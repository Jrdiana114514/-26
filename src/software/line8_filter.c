#include "include/line8_filter.h"

#include <stddef.h>
#include <string.h>

#define LINE8_X8_INDEX                 7U
#define LINE8_X8_BIT                  (1U << LINE8_X8_INDEX)
#define LINE8_X8_CONFIDENCE_MAX        3U
#define LINE8_X8_BLACK_THRESHOLD       3U
#define LINE8_X8_WHITE_THRESHOLD       1U

void line8_filter_reset(Line8Filter *filter)
{
    if (filter == NULL) {
        return;
    }

    memset(filter, 0, sizeof(*filter));
}

uint8_t line8_filter_update(Line8Filter *filter, uint8_t raw_line_mask)
{
    if (filter == NULL) {
        return 0U;
    }

    /* X1-X7 feed the controller immediately; latency here delays steering. */
    filter->filtered_mask =
        (raw_line_mask & (uint8_t)~LINE8_X8_BIT) |
        (filter->filtered_mask & LINE8_X8_BIT);

    /* X8 alone keeps hysteresis because this probe false-triggers on white. */
    if ((raw_line_mask & LINE8_X8_BIT) != 0U) {
        if (filter->confidence[LINE8_X8_INDEX] < LINE8_X8_CONFIDENCE_MAX) {
            filter->confidence[LINE8_X8_INDEX]++;
        }
        if (filter->confidence[LINE8_X8_INDEX] >=
            LINE8_X8_BLACK_THRESHOLD) {
            filter->confidence[LINE8_X8_INDEX] = LINE8_X8_CONFIDENCE_MAX;
            filter->filtered_mask |= LINE8_X8_BIT;
        }
    } else {
        if (filter->confidence[LINE8_X8_INDEX] > 0U) {
            filter->confidence[LINE8_X8_INDEX]--;
        }
        if (filter->confidence[LINE8_X8_INDEX] <=
            LINE8_X8_WHITE_THRESHOLD) {
            filter->filtered_mask &= (uint8_t)~LINE8_X8_BIT;
        }
    }

    return filter->filtered_mask;
}
