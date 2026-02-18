#ifndef CONTROL_PID_H
#define CONTROL_PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* PID Controller structure */
typedef struct
{
    float kp;
    float ki;
    float kd;

    float dt;               // Sampling time [s]

    float integral;
    float prevError;

    float outputMin;
    float outputMax;

    int antiWindup;         // 1 = enabled, 0 = disabled
} PID_Controller;

/* Initialize PID controller */
void PID_Init(PID_Controller *pid,
              float kp,
              float ki,
              float kd,
              float dt,
              float outputMin,
              float outputMax);

/* Reset PID internal states */
void PID_Reset(PID_Controller *pid);

/* Compute PID output */
float PID_Compute(PID_Controller *pid,
                  float setpoint,
                  float measurement);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_PID_H */
