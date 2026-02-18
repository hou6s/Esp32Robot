
#ifndef MOTOR_ACT_H
#define MOTOR_ACT_H

#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"
/*
 * L298N motor actuator driver for up to two motors.
 *
 * Each motor uses:
 *  - 1 PWM pin (ENx)
 *  - 2 direction pins (INx1, INx2)
 */

#define MOTOR_ACTUATOR_MAX_MOTORS 2

/* PWM configuration defaults */
#define MOTOR_ACTUATOR_PWM_FREQ_HZ 20000
#define MOTOR_ACTUATOR_PWM_RES_BITS 8

/* Initialize a motor (called once per motor, up to 2 motors). */
esp_err_t motorActuator_init(gpio_num_t pwm_pin,
							 gpio_num_t dir1_pin,
							 gpio_num_t dir2_pin);

/*
 * Set motor output by index.
 * pwmValue is signed: positive = forward, negative = reverse.
 * Magnitude is duty (0..(2^RES-1)).
 */
esp_err_t motorActuator_set(int index, int32_t pwmValue);

/* Stop all motors. */
void motorActuator_stopAll(void);

#endif /* MOTOR_ACT_H */
