#include "Metrics.h"

#include <limits.h>

static int32_t metrics_ticksToRpmSingle(int64_t ticks,
                                        int64_t period_us)
{
    if (period_us <= 0)
    {
        return 0;
    }

    double revolutions = (double)ticks / (double)METRICS_TICKS_PER_REV;
    double minutes = (double)period_us / 60000000.0;
    double rpm = revolutions / minutes;

    if (rpm > (double)INT32_MAX)
    {
        rpm = (double)INT32_MAX;
    }
    else if (rpm < (double)INT32_MIN)
    {
        rpm = (double)INT32_MIN;
    }

    return (int32_t)rpm;
}

velocity_msg_t metrics_ticksToRPM(encoder_ticks_t deltaTicks,
                                  int64_t period_us)
{
    velocity_msg_t out = {0};

    out.left_wheel = metrics_ticksToRpmSingle(deltaTicks.left_ticks,
                                              period_us);
    out.right_wheel = metrics_ticksToRpmSingle(deltaTicks.right_ticks,
                                               period_us);

    return out;
}
