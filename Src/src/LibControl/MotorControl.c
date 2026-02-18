#include "MotorControl.h"
#include "ControlPID.h"
#include "esp_log.h"
#include <stdlib.h>

static const char *C_TAG_MOTOR_CONTROL = "MOTOR_CONTROL";

static PID_Controller leftPid;
static PID_Controller rightPid;

static int32_t leftTargetRpm = 0;
static int32_t rightTargetRpm = 0;

static int32_t outputMin = 0;
static int32_t outputMax = 255;

static motorOutputCallback_t outputCb = NULL;

static void defaultOutputCb(int index, int32_t pwmValue)
{
    (void)index;
    (void)pwmValue;
    ESP_LOGI(C_TAG_MOTOR_CONTROL,
             "Default output cb called (index=%d pwm=%d)",
             index,
             (int)pwmValue);
}

void motorControl_init(float kp,
                       float ki,
                       float kd,
                       float dt,
                       int32_t oMin,
                       int32_t oMax)
{
    outputMin = oMin;
    outputMax = oMax;

    PID_Init(&leftPid, kp, ki, kd, dt, (float)outputMin,
             (float)outputMax);
    PID_Init(&rightPid, kp, ki, kd, dt, (float)outputMin,
             (float)outputMax);

    leftTargetRpm = 0;
    rightTargetRpm = 0;

    outputCb = defaultOutputCb;
}

void motorControl_setTargetRPM(int32_t leftRpm, int32_t rightRpm)
{
    leftTargetRpm = leftRpm;
    rightTargetRpm = rightRpm;
}

void motorControl_update(int32_t measuredLeftRpm,
                         int32_t measuredRightRpm)
{
    float leftOut = PID_Compute(&leftPid,
                                (float)leftTargetRpm,
                                (float)measuredLeftRpm);

    float rightOut = PID_Compute(&rightPid,
                                 (float)rightTargetRpm,
                                 (float)measuredRightRpm);

    /* Clamp outputs to configured integer range. */
    int32_t leftPwm = (int32_t)leftOut;

    if (leftPwm > outputMax)
    {
        leftPwm = outputMax;
    }
    else if (leftPwm < outputMin)
    {
        leftPwm = outputMin;
    }

    int32_t rightPwm = (int32_t)rightOut;

    if (rightPwm > outputMax)
    {
        rightPwm = outputMax;
    }
    else if (rightPwm < outputMin)
    {
        rightPwm = outputMin;
    }

    if (outputCb)
    {
        outputCb(0, leftPwm);
        outputCb(1, rightPwm);
    }
}

void motorControl_setOutputCallback(motorOutputCallback_t cb)
{
    if (cb)
    {
        outputCb = cb;
    }
    else
    {
        outputCb = defaultOutputCb;
    }
}
