#include "ControlPID.h"

/* Initialize PID parameters */
void PID_Init(PID_Controller *pid,
              float kp,
              float ki,
              float kd,
              float dt,
              float outputMin,
              float outputMax)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;

    pid->integral = 0.0f;
    pid->prevError = 0.0f;

    pid->outputMin = outputMin;
    pid->outputMax = outputMax;

    pid->antiWindup = 1;
}

/* Reset internal PID state */
void PID_Reset(PID_Controller *pid)
{
    pid->integral = 0.0f;
    pid->prevError = 0.0f;
}

/* Compute PID control output */
float PID_Compute(PID_Controller *pid,
                  float setpoint,
                  float measurement)
{
    float error = setpoint - measurement;

    /* Proportional */
    float P = pid->kp * error;

    /* Integral */
    pid->integral += error * pid->dt;
    float I = pid->ki * pid->integral;

    /* Derivative (on error) */
    float derivative = (error - pid->prevError) / pid->dt;
    float D = pid->kd * derivative;

    float output = P + I + D;

    /* Output saturation */
    if (output > pid->outputMax)
    {
        output = pid->outputMax;

        if (pid->antiWindup)
        {
            pid->integral -= error * pid->dt;
        }
    }
    else if (output < pid->outputMin)
    {
        output = pid->outputMin;

        if (pid->antiWindup)
        {
            pid->integral -= error * pid->dt;
        }
    }

    pid->prevError = error;

    return output;
}
