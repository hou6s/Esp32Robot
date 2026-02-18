#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

typedef void (*motorOutputCallback_t)(int index, int32_t pwmValue);

/* Initialize motor controller with PID params and output limits. */
void motorControl_init(float kp,
                       float ki,
                       float kd,
                       float dt,
                       int32_t outputMin,
                       int32_t outputMax);

/* Set desired target speed in RPM for left and right motors. */
void motorControl_setTargetRPM(int32_t leftRpm,
                               int32_t rightRpm);

/* Update controllers with measured RPMs and apply outputs. */
void motorControl_update(int32_t measuredLeftRpm,
                         int32_t measuredRightRpm);

/* Provide a callback that receives (index:0=left,1=right, pwmValue). */
void motorControl_setOutputCallback(motorOutputCallback_t cb);

#endif /* MOTOR_CONTROL_H */
