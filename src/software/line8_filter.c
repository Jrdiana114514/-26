#include "include/line8_filter.h"

#include <stddef.h>
#include <string.h>

#define LINE8_CONFIDENCE_MAX          3U
#define LINE8_BLACK_THRESHOLD         2U
#define LINE8_X8_BLACK_THRESHOLD      3U
#define LINE8_WHITE_THRESHOLD         1U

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

    for (uint8_t i = 0U; i < LINE8_FILTER_CHANNELS; ++i) {
        const uint8_t bit = (uint8_t)(1U << i);
        const uint8_t black_threshold =
            (i == 7U) ? LINE8_X8_BLACK_THRESHOLD : LINE8_BLACK_THRESHOLD;

        if ((raw_line_mask & bit) != 0U) {
            if (filter->confidence[i] < LINE8_CONFIDENCE_MAX) {
                filter->confidence[i]++;
            }
            if (filter->confidence[i] >= black_threshold) {
                filter->confidence[i] = LINE8_CONFIDENCE_MAX;
                filter->filtered_mask |= bit;
            }
        } else {
            if (filter->confidence[i] > 0U) {
                filter->confidence[i]--;
            }
            if (filter->confidence[i] <= LINE8_WHITE_THRESHOLD) {
                filter->filtered_mask &= (uint8_t)~bit;
            }
        }
    }

    return filter->filtered_mask;
}
