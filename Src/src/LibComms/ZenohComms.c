#include "ZenohComms.h"
#include "../LibIpc/ipc.h"
#include <inttypes.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/event_groups.h"
#include <zenoh-pico.h>
#include "esp_timer.h"
#include <string.h>

static const char *TAG = "ZENOH_CORE1";

#ifndef ESP_WIFI_SSID
    #define ESP_WIFI_SSID "DEFAULT_SSID"
    #pragma message("Warning: ESP_WIFI_SSID not defined, using default!")
#endif

#ifndef ESP_WIFI_PASS
    #define ESP_WIFI_PASS "DEFAULT_PASS"
    #pragma message("Warning: ESP_WIFI_PASS not defined, using default!")
#endif

#ifndef PC_ROUTER_IP
     #define PC_ROUTER_IP "tcp/192.168.1.139:7447"
#endif
#define WIFI_CONNECTED_BIT BIT0
static EventGroupHandle_t wifi_event_group;

static z_owned_session_t session;
static z_owned_publisher_t pub_counter;
static z_owned_publisher_t pub_counter2;
static z_owned_publisher_t pub_rtt;
static z_owned_publisher_t pub_encoder;

static void wifi_event_handler(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) esp_wifi_connect();
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) esp_wifi_connect();
}

static void wifi_init(void) {
    wifi_event_group = xEventGroupCreate();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);
    
    wifi_config_t wifi_config = { .sta = { .ssid = ESP_WIFI_SSID, .password = ESP_WIFI_PASS } };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);
    xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
    ESP_LOGI(TAG, "WiFi Connected.");
}

static void reset_handler(z_loaned_sample_t *sample, void *arg) {
    robot_msg_t msg = { .type = MSG_TYPE_RESET_CMD, .payload = NULL };
    xQueueSend(q_from_zenoh, &msg, 0);
}

static void velocity_handler(z_loaned_sample_t *sample, void *arg) {
    z_owned_slice_t slice;
    if (z_bytes_to_slice(z_sample_payload(sample), &slice) != Z_OK) {
        return;
    }

    const z_loaned_slice_t *loaned = z_loan(slice);
    const uint8_t *data = z_slice_data(loaned);
    size_t len = z_slice_len(loaned);

    if (data != NULL && len >= (sizeof(int32_t) * 2)) {
        velocity_msg_t *p_velocity = malloc(sizeof(velocity_msg_t));
        if (p_velocity) {
            memcpy(&p_velocity->left_wheel, data, sizeof(int32_t));
            memcpy(&p_velocity->right_wheel, data + sizeof(int32_t), sizeof(int32_t));

            robot_msg_t msg = {
                .type = MSG_TYPE_VELOCITY_COMMAND,
                .payload = p_velocity,
                .payload_len = sizeof(velocity_msg_t)
            };

            if (xQueueSend(q_from_zenoh, &msg, 0) != pdPASS) {
                free(p_velocity);
            }
        }
    }

    z_drop(z_move(slice));
}

void rtt_pong_handler(z_loaned_sample_t *sample, void *arg) {
    // 1. Get the Key Expression (the topic name)
    z_view_string_t keystr;
    z_keyexpr_as_view_string(z_sample_keyexpr(sample), &keystr);
    
    // 2. Safely extract the payload into a managed string structure
    // Even if it's binary data, Zenoh-pico treats it as a byte array here
    z_owned_string_t value;
    z_bytes_to_string(z_sample_payload(sample), &value);

    // 3. Get the raw pointer and the length safely via the API
    const char* raw_ptr = z_string_data(z_string_loan(&value));
    size_t length = z_string_len(z_string_loan(&value));

    // 4. Reconstruct the int64_t from the bytes
    if (length >= sizeof(int64_t)) {
        int64_t t0;
        memcpy(&t0, raw_ptr, sizeof(int64_t));
        int64_t rtt = esp_timer_get_time() - t0;
        ESP_LOGI("RTT", "Network Latency: %.2f ms", rtt / 1000.0);
        

        // Prepare the message for the Control Core (Core 0)
        rtt_ping_msg_t *p_ping = malloc(sizeof(rtt_ping_msg_t));
        if (p_ping) {
            p_ping->start_time = t0;

            robot_msg_t msg = {
                .type = MSG_TYPE_RTT_PING,
                .payload = p_ping,
                .payload_len = sizeof(rtt_ping_msg_t)
            };
            
            if (xQueueSend(q_from_zenoh, &msg, 0) != pdPASS) {
                free(p_ping);
            }
        }
    } else {
        printf(" >> [RTT Handler] Received unexpected payload length: %zu\n", length);
    }

    // 5. IMPORTANT: Clean up the managed string
    z_string_drop(z_string_move(&value));
}


static void zenoh_task(void *arg) {
    ESP_LOGI(TAG, "Zenoh task starting");
    nvs_flash_init();
    ESP_LOGI(TAG, "Initializing WiFi...");
    wifi_init();
    ESP_LOGI(TAG, "WiFi init done");

    z_owned_config_t config;
    z_config_default(&config);
    zp_config_insert(z_loan_mut(config), Z_CONFIG_CONNECT_KEY, PC_ROUTER_IP);
    zp_config_insert(z_loan_mut(config), Z_CONFIG_MULTICAST_SCOUTING_KEY, "false"); //?

    ESP_LOGI(TAG, "Opening Zenoh session...");
    if (z_open(&session, z_move(config), NULL) < 0) {
        ESP_LOGE(TAG, "Zenoh session failed!");
        vTaskDelete(NULL);
    }
    ESP_LOGI(TAG, "Zenoh session opened");

    ESP_LOGI(TAG, "Starting Zenoh read/lease tasks...");
    zp_start_read_task(z_loan_mut(session), NULL);
    zp_start_lease_task(z_loan_mut(session), NULL);
    ESP_LOGI(TAG, "Zenoh read/lease tasks started");

////////////////////////SUBSCRIBERS////////////////////////////////////////
    ESP_LOGI(TAG, "Declaring subscribers...");
    z_owned_closure_sample_t cb, cb_rtt, cb_velocity;
    z_view_keyexpr_t ke_sub, ke_pong, ke_velocity;
    z_owned_subscriber_t sub, sub_pong, sub_velocity;
    z_closure(&cb_rtt, rtt_pong_handler, NULL, NULL);
    z_closure(&cb, reset_handler, NULL, NULL);
    z_closure(&cb_velocity, velocity_handler, NULL, NULL);
    z_view_keyexpr_from_str_unchecked(&ke_sub, "robot/cmd/reset");
    z_view_keyexpr_from_str_unchecked(&ke_pong, "robot/pong");
    z_view_keyexpr_from_str_unchecked(&ke_velocity, "robot/cmd/velocity");
    z_declare_subscriber(z_loan(session), &sub, z_loan(ke_sub), z_move(cb), NULL);
    z_declare_subscriber(z_loan(session), &sub_pong, z_loan(ke_pong), z_move(cb_rtt), NULL);
    z_declare_subscriber(z_loan(session), &sub_velocity, z_loan(ke_velocity), z_move(cb_velocity), NULL);
    ESP_LOGI(TAG, "Subscribers declared");

/////////////////////////PUBLISHERS///////////////////////////////////////
    ESP_LOGI(TAG, "Declaring publishers...");
    z_view_keyexpr_t ke1, ke2, ke_rtt, ke_encoder;
    z_view_keyexpr_from_str_unchecked(&ke1, "robot/counter");
    z_view_keyexpr_from_str_unchecked(&ke2, "robot/counter2");
    z_view_keyexpr_from_str_unchecked(&ke_rtt, "robot/ping");
    z_view_keyexpr_from_str_unchecked(&ke_encoder, "robot/encoder_ticks");
    z_declare_publisher(z_loan(session), &pub_counter, z_loan(ke1), NULL);
    z_declare_publisher(z_loan(session), &pub_counter2, z_loan(ke2), NULL);
    z_declare_publisher(z_loan(session), &pub_rtt, z_loan(ke_rtt), NULL);
    z_declare_publisher(z_loan(session), &pub_encoder, z_loan(ke_encoder), NULL);
    ESP_LOGI(TAG, "Publishers declared");

    ESP_LOGI(TAG, "Zenoh running on Core %d", xPortGetCoreID());

    robot_msg_t inbound;
    while (1) {
        ESP_LOGI(TAG, "Waiting for messages from Control Core...");
        if (xQueueReceive(q_to_zenoh, &inbound, portMAX_DELAY)) {
            ESP_LOGI(TAG, "Dequeued msg type=%d len=%" PRIu32, (int)inbound.type, inbound.payload_len);
            z_owned_bytes_t payload_bytes;

            switch (inbound.type) {
                case MSG_TYPE_COUNTER: {
                    counter_msg_t *data = (counter_msg_t*)inbound.payload;
                    char buf[16];
                    int len = snprintf(buf, sizeof(buf), "%" PRIu32, data->value);
                    z_bytes_copy_from_buf(&payload_bytes, (const uint8_t*)buf, len);
                    z_publisher_put(z_loan(pub_counter), z_move(payload_bytes), NULL);
                    break;
                }

                case MSG_TYPE_COUNTER_STR: {
                    info_string_msg_t *data = (info_string_msg_t*)inbound.payload;
                    z_bytes_copy_from_buf(&payload_bytes, (const uint8_t*)data->text, inbound.payload_len);
                    z_publisher_put(z_loan(pub_counter2), z_move(payload_bytes), NULL);
                    break;
                }

                case MSG_TYPE_RTT_PING: {
                    rtt_ping_msg_t *data = (rtt_ping_msg_t*)inbound.payload;
                    z_owned_bytes_t bytes;
                    z_bytes_copy_from_buf(&bytes, (const uint8_t*)&data->start_time, sizeof(int64_t));
                    z_publisher_put(z_loan(pub_rtt), z_move(bytes), NULL);
                    break;
                }

                case MSG_TYPE_ENCODER_TICKS: {
                    encoder_ticks_t *data = (encoder_ticks_t*)inbound.payload;
                    int64_t buf[2] = { data->left_ticks, data->right_ticks };
                    ESP_LOGI(TAG, "Publish encoder ticks: left=%" PRId64 " right=%" PRId64,
                             data->left_ticks, data->right_ticks);
                    z_owned_bytes_t bytes;
                    z_bytes_copy_from_buf(&bytes, (const uint8_t*)buf, sizeof(buf));
                    z_publisher_put(z_loan(pub_encoder), z_move(bytes), NULL);
                    break;
                }
                
                case MSG_TYPE_RESET_CMD:
                    ESP_LOGE(TAG, "Error, \"MSG_TYPE_RESET_CMD\" case not expected");
                    break;

                default:
                    ESP_LOGE(TAG, "Error, case not contemplated.");
            }

            if (inbound.payload) free(inbound.payload);
        }
    }
}


void zenoh_comms_start(void) 
{
    BaseType_t ok = xTaskCreatePinnedToCore(zenoh_task, "zenoh_task", 8192, NULL, 10, NULL, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create zenoh_task");
    } else {
        ESP_LOGI(TAG, "zenoh_task created SI TARDA EN SALIR MIRA QUE HAYAS METIDO BIEN LA CONTRA DE LA WIFI JAVIIER");
    }
}