#ifndef LINE8_FILTER_H
#define LINE8_FILTER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LINE8_FILTER_CHANNELS 8U

typedef struct {
    uint8_t confidence[LINE8_FILTER_CHANNELS];
    uint8_t filtered_mask;
} Line8Filter;

void line8_filter_reset(Line8Filter *filter);

/*
 * raw_line_mask uses the controller convention: bit i = 1 when Xi sees black.
 * X1..X7 need two consecutive black samples; the noise-prone X8 needs three.
 */
uint8_t line8_filter_update(Line8Filter *filter, uint8_t raw_line_mask);

#ifdef __cplusplus
}
#endif

#endif /* LINE8_FILTER_H */
