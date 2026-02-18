#include "LibEncoder.h"

// This function runs in the Interrupt context (ISR)
static bool pcnt_on_reach(pcnt_unit_handle_t unit, 
                         const pcnt_watch_event_data_t *edata, 
                         void *user_ctx)
{
    rotary_encoder_t *encoder = (rotary_encoder_t *)user_ctx;
    // Add the limit reached to our 64-bit accumulator
    encoder->accumulator += edata->watch_point_value;
    return false;
}

esp_err_t rotary_encoder_init
(
    rotary_encoder_t *encoder, 
    gpio_num_t gpio_a, 
    gpio_num_t gpio_b
)
{
    encoder->accumulator = 0;
    encoder->high_limit = 20000;
    encoder->low_limit = -20000;

    encoder->lock = xSemaphoreCreateMutex();
    if (encoder->lock == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    pcnt_unit_config_t unit_config = {
        .high_limit = encoder->high_limit,
        .low_limit = encoder->low_limit,
    };

    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &encoder->unit));

    // Channel configurations (A and B for 4x Quadrature)
    pcnt_chan_config_t chan_a_config = { .edge_gpio_num = gpio_a, 
                                         .level_gpio_num = gpio_b };
    pcnt_channel_handle_t chan_a;
    pcnt_new_channel(encoder->unit, &chan_a_config, &chan_a);

    pcnt_chan_config_t chan_b_config = { .edge_gpio_num = gpio_b, 
                                         .level_gpio_num = gpio_a };
    pcnt_channel_handle_t chan_b;
    pcnt_new_channel(encoder->unit, &chan_b_config, &chan_b);

    // Set actions for 4x encoding
    pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, 
                                         PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, 
                                          PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, 
                                         PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, 
                                          PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    // Register watchpoints for overflow/underflow
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder->unit, encoder->high_limit));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder->unit, encoder->low_limit));

    pcnt_event_callbacks_t cbs = { .on_reach = pcnt_on_reach };
    ESP_ERROR_CHECK(pcnt_unit_register_event_callbacks(encoder->unit, &cbs, encoder));

    pcnt_unit_enable(encoder->unit);
    pcnt_unit_clear_count(encoder->unit);
    return pcnt_unit_start(encoder->unit);
}

esp_err_t rotary_encoder_get_value(rotary_encoder_t *encoder, int64_t *value)
{
    if (encoder == NULL || value == NULL || encoder->lock == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (xSemaphoreTake(encoder->lock, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        int hw_count = 0;
        pcnt_unit_get_count(encoder->unit, &hw_count);
        *value = encoder->accumulator + hw_count;
        xSemaphoreGive(encoder->lock);
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}