#ifndef LIB_ENCODER_H
#define LIB_ENCODER_H

#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

typedef struct 
{
    pcnt_unit_handle_t unit;
    SemaphoreHandle_t lock;
    int64_t accumulator;   // Stores total count beyond 16-bit
    int high_limit;        // Hardware limit
    int low_limit;         // Hardware limit
} rotary_encoder_t;

esp_err_t rotary_encoder_init
(
    rotary_encoder_t *encoder, 
    gpio_num_t gpio_a, 
    gpio_num_t gpio_b
);

esp_err_t rotary_encoder_get_value
(
    rotary_encoder_t *encoder, 
    int64_t *value
);

#endif