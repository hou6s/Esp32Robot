#ifndef IPC_H
#define IPC_H

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "../LibMsg/RobotMsgs.h"

extern QueueHandle_t q_to_zenoh;   // Core 0 -> Core 1
extern QueueHandle_t q_from_zenoh; // Core 1 -> Core 0

void ipc_init(void);

#endif