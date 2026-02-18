#include "ControlTask.h"

static const char *C_TAG_CONTROL_CORE0 = "CONTROL_CORE0";


rotary_encoder_t r_encoderLeft;
rotary_encoder_t r_encoderRight;

velocity_msg_t r_velocity_cmd;
bool r_velocity_updated;

const int64_t r_encoderPeriodUS = 1000000LL / ENCODER_FREQ_HZ;
const int64_t r_queuePollPeriodUS = 1000000LL / QUEUE_POLL_FREQ_HZ;
const int64_t r_counterPeriodUS = 1000000LL / COUNTER_FREQ_HZ;

int64_t r_lastEncoderUS;
int64_t r_lastQueueUS;
int64_t r_lastCounterUS;

static void applyMotorOutput(int index, int32_t pwmValue)
{
    static uint32_t log_divider = 0;

        ESP_LOGI(C_TAG_CONTROL_CORE0,
                 "applyMotorOutput index=%d pwm=%d",
                 index,
                 (int)pwmValue);
    motorActuator_set(index, pwmValue);
}

/*
void monitor(void) {
    printf("\n--- MEMORY MONITOR ---\n");
    printf("Free Heap: %" PRIu32 " bytes\n", esp_get_free_heap_size());
    printf("Control Task Stack Left: %u words\n", uxTaskGetStackHighWaterMark(NULL));
    printf("----------------------\n");
} 
*/

void receiveObjectives(void)
{
    robot_msg_t inbound;

    while (xQueueReceive(q_from_zenoh, &inbound, 0) == pdPASS)
    {
        switch (inbound.type)
        {
            case MSG_TYPE_VELOCITY_COMMAND:
            {
                velocity_msg_t *received = (velocity_msg_t *)inbound.payload;
                r_velocity_cmd = *received;
                r_velocity_updated = true;
                break;
            }

            default:
            {
                break;
            }
        }

        if (inbound.payload)
        {
            free(inbound.payload);
        }
    }
}

encoder_ticks_t readEncoderTicks(void)
{
    /* Read total ticks from encoder instances. */
    
    encoder_ticks_t ticks = {0, 0};
    int64_t pos = 0;
    rotary_encoder_get_value(&r_encoderLeft, &pos);
    ticks.left_ticks = pos;
    pos = 0;
    rotary_encoder_get_value(&r_encoderRight, &pos);
    ticks.right_ticks = pos;

        ESP_LOGI(C_TAG_CONTROL_CORE0,
                 "Encoder ticks read: left=%" PRId64 " right=%" PRId64,
                 ticks.left_ticks,
                 ticks.right_ticks);
    return ticks;
}

bool queueSendEncoderTicks(encoder_ticks_t encoderTicks)
{
    bool success = false;

    encoder_ticks_t *pEncoderTicksLecture = malloc(
        sizeof(encoder_ticks_t));

    if (!pEncoderTicksLecture)
    {
        return false;
    }

    *pEncoderTicksLecture = encoderTicks;

    robot_msg_t msg =
    {
        .type = MSG_TYPE_ENCODER_TICKS,
        .payload = pEncoderTicksLecture,
        .payload_len = sizeof(encoder_ticks_t)
    };

    if (xQueueSend(q_to_zenoh, &msg, 0) == pdPASS)
    {
        success = true; // Propietario hilo de mensajería

        ESP_LOGI(C_TAG_CONTROL_CORE0,
                    "Queued encoder ticks: left=%" PRId64 " right=%" PRId64,
                    encoderTicks.left_ticks,
                    encoderTicks.right_ticks);
    }
    else
    {
        ESP_LOGW(C_TAG_CONTROL_CORE0, "Failed to enqueue encoder ticks");
        free(pEncoderTicksLecture);
        success = false;
    }

    return success;
}

void initDevices()
{
    //Inicialización de dispositivos (motores, sensores, etc)
        /* Motor controller: sample PID params and limits. */
    motorControl_init(0.1f,  //P
                     0.01f,  //I
                     0.005f, //D
                     0.02f,  //dt (s) 50Hz
                     -255,   //min output
                     255);   //max output

    motorActuator_init(PIN_DEF_MOTOR_LEFT_PWM, PIN_DEF_MOTOR_LEFT_DIR1, PIN_DEF_MOTOR_LEFT_DIR2);
    motorActuator_init(PIN_DEF_MOTOR_RIGHT_PWM, PIN_DEF_MOTOR_RIGHT_DIR1, PIN_DEF_MOTOR_RIGHT_DIR2);
    

    /* Create encoder instances. ticksPerRev should match your hardware. */
    esp_err_t err = rotary_encoder_init(&r_encoderLeft, PIN_DEF_ENCODER_LEFT_A, PIN_DEF_ENCODER_LEFT_B);
    if (err != ESP_OK)
    {
        ESP_LOGE(C_TAG_CONTROL_CORE0, "Failed to init left encoder: %d", err);
    }

    err = rotary_encoder_init(&r_encoderRight, PIN_DEF_ENCODER_RIGHT_A, PIN_DEF_ENCODER_RIGHT_B);
    if (err != ESP_OK)
    {
        ESP_LOGE(C_TAG_CONTROL_CORE0, "Failed to init right encoder: %d", err);
    }

    motorControl_setOutputCallback(applyMotorOutput);

}

void control_task(void *arg)
{
    ESP_LOGI(C_TAG_CONTROL_CORE0,
             "Control Loop active on Core %d",
             xPortGetCoreID());

    initDevices();

    // Give Zenoh/WiFi time to start before flooding the queue
    vTaskDelay(pdMS_TO_TICKS(2000));

    const TickType_t minDelayTicks = pdMS_TO_TICKS(5);
    uint32_t counter = 0;

    encoder_ticks_t lastEncoderTicks = {0, 0};

    while(true)
    {
        int64_t now = esp_timer_get_time();

        // Leer cola de mensajería q_from_zenoh
        if (now - r_lastQueueUS >= r_queuePollPeriodUS)
        {
            receiveObjectives();
            r_lastQueueUS = now;
        }

        // Apply velocity command to motor controller if updated.
        if (r_velocity_updated)
        {
            motorControl_setTargetRPM(r_velocity_cmd.left_wheel,
                                      r_velocity_cmd.right_wheel);
            r_velocity_updated = false;
        }

        // Leer encoders y enviar a la cola q_to_zenoh
        if (now - r_lastEncoderUS >= r_encoderPeriodUS)
        {
            encoder_ticks_t encoderTicks = readEncoderTicks();
            queueSendEncoderTicks(encoderTicks);
            encoder_ticks_t deltaTicks = {
                .left_ticks = encoderTicks.left_ticks - lastEncoderTicks.left_ticks,
                .right_ticks = encoderTicks.right_ticks - lastEncoderTicks.right_ticks
            };

            velocity_msg_t measuredRPM = metrics_ticksToRPM(deltaTicks,
                                                         r_encoderPeriodUS);

            motorControl_update(measuredRPM.left_wheel, measuredRPM.right_wheel);

            lastEncoderTicks = encoderTicks;
            r_lastEncoderUS = now;
        }

        // Hacer codigo para manejo de los motores aqui

        // Enviar contador como keepalive.
        if (now - r_lastCounterUS >= r_counterPeriodUS)
        {
            counter_msg_t *pCounter = malloc(sizeof(counter_msg_t));

            if (pCounter)
            {
                pCounter->value = counter;

                robot_msg_t msg =
                {
                    .type = MSG_TYPE_COUNTER,
                    .payload = pCounter,
                    .payload_len = sizeof(counter_msg_t)
                };

                if (xQueueSend(q_to_zenoh, &msg, 0) != pdPASS)
                {
                    ESP_LOGI(C_TAG_CONTROL_CORE0,
                    "Failed to queue counter: value=%d", counter);
                    free(pCounter);
                }
                else
                {
                    ESP_LOGI(C_TAG_CONTROL_CORE0,
                    "Queued counter: value=%d", counter);
                }
            }

            counter++;
            r_lastCounterUS = now;
        }

        // Evitar bloqueo total
        vTaskDelay((minDelayTicks == 0) ? 1 : minDelayTicks);
    }
}

void zenoh_controller_start(void) 
{
    xTaskCreatePinnedToCore(control_task, "control_task", 4096, NULL, 5, NULL, 1);
}
