#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "../LibIpc/ipc.h"
#include "../LibPin/PinDef.h"
#include "../LibMetrics/Metrics.h"

#include "LibEncoder.h"
#include "MotorControl.h"
#include "MotorAct.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include <inttypes.h>
#include <stdlib.h>
#include <stddef.h>

#define ENCODER_FREQ_HZ 3
#define COUNTER_FREQ_HZ 3
#define QUEUE_POLL_FREQ_HZ 3

extern velocity_msg_t r_velocity_cmd;
extern bool r_velocity_updated;

extern const int64_t r_encoderPeriodUS;
extern const int64_t r_queuePollPeriodUS;
extern const int64_t r_counterPeriodUS;

extern int64_t r_lastEncoderUS;
extern int64_t r_lastQueueUS;
extern int64_t r_lastCounterUS;

void zenoh_controller_start(void);

#endif /* CONTROL_TASK_H */