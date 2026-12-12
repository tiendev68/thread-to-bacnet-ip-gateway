/*
 * datetime_port.c — ESP32 platform port for bacnet-stack datetime functions.
 *
 * Provides datetime_init() and datetime_local() using ESP-IDF newlib time
 * functions (time/localtime).  SNTP is not wired here; the gateway does not
 * require accurate wall-clock time for basic operation.  When the system
 * clock is not set, all returned values default to epoch (1900-01-01 00:00).
 */
#include <time.h>
#include <stdbool.h>
#include <stdint.h>
#include "bacnet/datetime.h"

void datetime_init(void)
{
    /* no-op: newlib time is initialised by ESP-IDF startup */
}

bool datetime_local(BACNET_DATE *bdate, BACNET_TIME *btime,
                    int16_t *utc_offset_minutes, bool *dst_active)
{
    time_t now = time(NULL);
    struct tm *t = localtime(&now);
    if (!t) return false;

    datetime_set_date(bdate,
                      (uint16_t)t->tm_year + 1900,
                      (uint8_t)t->tm_mon + 1,
                      (uint8_t)t->tm_mday);
    datetime_set_time(btime,
                      (uint8_t)t->tm_hour,
                      (uint8_t)t->tm_min,
                      (uint8_t)t->tm_sec,
                      0);
    if (utc_offset_minutes) *utc_offset_minutes = 0;
    if (dst_active)         *dst_active = (t->tm_isdst > 0);
    return true;
}

void datetime_timesync(BACNET_DATE *bdate, BACNET_TIME *btime, bool utc)
{
    (void)bdate; (void)btime; (void)utc;
}
