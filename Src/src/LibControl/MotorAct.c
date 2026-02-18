
#include "MotorAct.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include <stdbool.h>

typedef struct
{
	gpio_num_t pwm_pin;
	gpio_num_t dir1_pin;
	gpio_num_t dir2_pin;
	ledc_channel_t channel;
	bool initialized;
} motor_actuator_t;

static const char *C_TAG_MOTOR_ACT = "MOTOR_ACT";

static motor_actuator_t motors[MOTOR_ACTUATOR_MAX_MOTORS];
static int motor_count = 0;
static bool pwm_timer_initialized = false;

static inline uint32_t motorActuator_maxDuty(void)
{
	return (1U << MOTOR_ACTUATOR_PWM_RES_BITS) - 1U;
}

static esp_err_t motorActuator_initPwmTimer(void)
{
	if (pwm_timer_initialized)
	{
		return ESP_OK;
	}

	ledc_timer_config_t ledc_timer = {
		.speed_mode = LEDC_LOW_SPEED_MODE,
		.timer_num = LEDC_TIMER_0,
		.duty_resolution = MOTOR_ACTUATOR_PWM_RES_BITS,
		.freq_hz = MOTOR_ACTUATOR_PWM_FREQ_HZ,
		.clk_cfg = LEDC_AUTO_CLK
	};

	esp_err_t err = ledc_timer_config(&ledc_timer);
	if (err == ESP_OK)
	{
		pwm_timer_initialized = true;
	}
	return err;
}

esp_err_t motorActuator_init(gpio_num_t pwm_pin,
							 gpio_num_t dir1_pin,
							 gpio_num_t dir2_pin)
{
	if (motor_count >= MOTOR_ACTUATOR_MAX_MOTORS)
	{
		ESP_LOGE(C_TAG_MOTOR_ACT, "Motor limit reached");
		return ESP_ERR_NO_MEM;
	}

	esp_err_t err = motorActuator_initPwmTimer();
	if (err != ESP_OK)
	{
		ESP_LOGE(C_TAG_MOTOR_ACT, "LEDC timer init failed (%d)", err);
		return err;
	}

	gpio_config_t io_conf = {
		.pin_bit_mask = (1ULL << dir1_pin) | (1ULL << dir2_pin),
		.mode = GPIO_MODE_OUTPUT,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE
	};
	err = gpio_config(&io_conf);
	if (err != ESP_OK)
	{
		ESP_LOGE(C_TAG_MOTOR_ACT, "GPIO config failed (%d)", err);
		return err;
	}

	ledc_channel_t channel = (ledc_channel_t)motor_count;

	ledc_channel_config_t ledc_channel = {
		.gpio_num = pwm_pin,
		.speed_mode = LEDC_LOW_SPEED_MODE,
		.channel = channel,
		.timer_sel = LEDC_TIMER_0,
		.duty = 0,
		.hpoint = 0
	};

	err = ledc_channel_config(&ledc_channel);
	if (err != ESP_OK)
	{
		ESP_LOGE(C_TAG_MOTOR_ACT, "LEDC channel init failed (%d)", err);
		return err;
	}

	motors[motor_count].pwm_pin = pwm_pin;
	motors[motor_count].dir1_pin = dir1_pin;
	motors[motor_count].dir2_pin = dir2_pin;
	motors[motor_count].channel = channel;
	motors[motor_count].initialized = true;

	gpio_set_level(dir1_pin, 0);
	gpio_set_level(dir2_pin, 0);

	motor_count++;

	ESP_LOGI(C_TAG_MOTOR_ACT,
			 "Motor %d initialized (PWM=%d DIR1=%d DIR2=%d)",
			 motor_count - 1,
			 (int)pwm_pin,
			 (int)dir1_pin,
			 (int)dir2_pin);

	return ESP_OK;
}

esp_err_t motorActuator_set(int index, int32_t pwmValue)
{
	if (index < 0 || index >= motor_count || !motors[index].initialized)
	{
		return ESP_ERR_INVALID_ARG;
	}

	motor_actuator_t *motor = &motors[index];

	if (pwmValue == 0)
	{
		gpio_set_level(motor->dir1_pin, 0);
		gpio_set_level(motor->dir2_pin, 0);
	}
	else if (pwmValue > 0)
	{
		gpio_set_level(motor->dir1_pin, 1);
		gpio_set_level(motor->dir2_pin, 0);
	}
	else
	{
		gpio_set_level(motor->dir1_pin, 0);
		gpio_set_level(motor->dir2_pin, 1);
		pwmValue = -pwmValue;
	}

	uint32_t maxDuty = motorActuator_maxDuty();
	uint32_t duty = (pwmValue > (int32_t)maxDuty) ? maxDuty : (uint32_t)pwmValue;

	esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE,
								 motor->channel,
								 duty);
	if (err == ESP_OK)
	{
		err = ledc_update_duty(LEDC_LOW_SPEED_MODE, motor->channel);
	}

	return err;
}

void motorActuator_stopAll(void)
{
	for (int i = 0; i < motor_count; ++i)
	{
		motorActuator_set(i, 0);
	}
}
