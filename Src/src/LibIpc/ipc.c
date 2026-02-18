#include "ipc.h"
#include "esp_log.h"

QueueHandle_t q_to_zenoh = NULL;
QueueHandle_t q_from_zenoh = NULL;

void ipc_init(void) 
{
    q_to_zenoh   = xQueueCreate(10, sizeof(robot_msg_t));
    q_from_zenoh = xQueueCreate(10, sizeof(robot_msg_t));
    if (q_to_zenoh == NULL || q_from_zenoh == NULL) {
        ESP_LOGE("IPC", "Failed to create IPC Queues!");
    }
    else
    {
        ESP_LOGI("IPC", "Queues initialized");
    }
}