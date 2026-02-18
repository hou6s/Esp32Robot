#include "LibIpc/ipc.h"
#include "LibComms/ZenohComms.h"
#include "esp_log.h"
#include "LibControl/ControlTask.h"
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

void monitor(void) {
    printf("\n--- MEMORY MONITOR ---\n");
    printf("Free Heap: %" PRIu32 " bytes\n", esp_get_free_heap_size());
    printf("Min Free Heap ever: %" PRIu32 " bytes\n", esp_get_minimum_free_heap_size());
    
    // Optional: Check the high water mark of the task stacks to see if they are close to overflowing
    printf("Control Task Stack Left: %u words\n", uxTaskGetStackHighWaterMark(NULL));
    printf("----------------------\n");
}
/*
void control_task(void *arg) {
    uint32_t count = 0;

    ESP_LOGI(TAG, "Control Loop active on Core %d", xPortGetCoreID());

    while (1) {
        robot_msg_t inbound;
        while (xQueueReceive(q_from_zenoh, &inbound, 0) == pdPASS) {
            switch (inbound.type) {
                case MSG_TYPE_RESET_CMD:
                    count = 0;
                    ESP_LOGW(TAG, "Counter Reset via Zenoh Command");
                    break;

                case MSG_TYPE_RTT_PING: {
                    //int64_t *sent_time = (int64_t*)inbound.payload;
                    //int64_t rtt = esp_timer_get_time() - *sent_time;
                    //ESP_LOGI(TAG, "After process Latency: %.2f ms", rtt / 1000.0);
                    break;
                }
                default: break;
            }
            // Free the memory allocated by the generic_input_handler
            if (inbound.payload) free(inbound.payload);
        }

        // --- 1. Send Counter ---
        // USED AS KEEPALIVE
        //TODO: After analysis and test, core 0 needs to be processing messages quite,
        // frequently in order to have good ping results and fast comms, probably
        // enters sleep mode?
        
        counter_msg_t *p_counter = malloc(sizeof(counter_msg_t));
        if (p_counter) {
            p_counter->value = count;

            robot_msg_t msg = {
                .type = MSG_TYPE_COUNTER,
                .payload = p_counter,
                .payload_len = sizeof(counter_msg_t)
            };
            
            if (xQueueSend(q_to_zenoh, &msg, 0) != pdPASS) free(p_counter);
        }
        
        // --- 2. Send Info String (Counter2) ---
        info_string_msg_t *p_info = malloc(sizeof(info_string_msg_t));
        if (p_info) {
            p_info->length = snprintf(p_info->text, sizeof(p_info->text), 
                                     "Iteration number: %" PRIu32, count);

            robot_msg_t msg = {
                .type = MSG_TYPE_COUNTER_STR,
                .payload = p_info,
                .payload_len = p_info->length // We send only the actual string length
            };

            if (xQueueSend(q_to_zenoh, &msg, 0) != pdPASS) free(p_info);
        }
        

        // --- 3. Send Ping Msg ---
        if(count%100 == 0)
        {
            rtt_ping_msg_t *p_ping = malloc(sizeof(rtt_ping_msg_t));
            if (p_ping) {
                p_ping->start_time = esp_timer_get_time(); // Get time in microseconds
                robot_msg_t msg = {
                    .type = MSG_TYPE_RTT_PING,
                    .payload = p_ping,
                    .payload_len = sizeof(rtt_ping_msg_t)
                };
                if (xQueueSend(q_to_zenoh, &msg, 0) != pdPASS) free(p_ping);
            }
        }

        count++;
        //monitor();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
*/


void app_main(void) {
    esp_log_level_set("CONTROL_CORE0", ESP_LOG_INFO);
    esp_log_level_set("ZENOH_CORE1", ESP_LOG_INFO);
    vTaskDelay(pdMS_TO_TICKS(2000));
    ipc_init();
    vTaskDelay(pdMS_TO_TICKS(2000));
    zenoh_comms_start();
    vTaskDelay(pdMS_TO_TICKS(10000));
    zenoh_controller_start();

    //xTaskCreatePinnedToCore(control_task, "control_task", 4096, NULL, 10, NULL, 1);
}