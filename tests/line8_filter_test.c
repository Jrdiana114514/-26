#include "include/line8_filter.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static void test_short_x8_false_black_is_rejected(void)
{
    Line8Filter filter;
    line8_filter_reset(&filter);

    assert(line8_filter_update(&filter, 0x80U) == 0x00U);
    assert(line8_filter_update(&filter, 0x80U) == 0x00U);
    assert(line8_filter_update(&filter, 0x00U) == 0x00U);
}

static void test_persistent_x8_black_is_accepted(void)
{
    Line8Filter filter;
    line8_filter_reset(&filter);

    assert(line8_filter_update(&filter, 0x80U) == 0x00U);
    assert(line8_filter_update(&filter, 0x80U) == 0x00U);
    assert(line8_filter_update(&filter, 0x80U) == 0x80U);
}

static void test_normal_channel_rejects_one_sample_changes(void)
{
    Line8Filter filter;
    line8_filter_reset(&filter);

    /* A single 10 ms black sample is too short to steer the car. */
    assert(line8_filter_update(&filter, 0x08U) == 0x00U);
    assert(line8_filter_update(&filter, 0x00U) == 0x00U);

    /* Two consistent samples confirm black and two confirm white. */
    assert(line8_filter_update(&filter, 0x08U) == 0x00U);
    assert(line8_filter_update(&filter, 0x08U) == 0x08U);
    assert(line8_filter_update(&filter, 0x00U) == 0x08U);
    assert(line8_filter_update(&filter, 0x00U) == 0x00U);
}

static void test_x8_still_requires_two_white_samples_to_clear(void)
{
    Line8Filter filter;
    line8_filter_reset(&filter);

    (void)line8_filter_update(&filter, 0x80U);
    (void)line8_filter_update(&filter, 0x80U);
    assert(line8_filter_update(&filter, 0x80U) == 0x80U);
    assert(line8_filter_update(&filter, 0x00U) == 0x80U);
    assert(line8_filter_update(&filter, 0x00U) == 0x00U);
}

int main(void)
{
    test_short_x8_false_black_is_rejected();
    test_persistent_x8_black_is_accepted();
    test_normal_channel_rejects_one_sample_changes();
    test_x8_still_requires_two_white_samples_to_clear();
    puts("line8_filter_test: PASS");
    return 0;
}
