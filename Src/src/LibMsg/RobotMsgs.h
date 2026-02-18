#ifndef ROBOT_MSGS_H
#define ROBOT_MSGS_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t value;
} counter_msg_t;

typedef struct {
    char text[64];
    uint32_t length;
} info_string_msg_t;

typedef struct 
{
    uint8_t data[1024];
    uint32_t lenght;
} lidar_msg_t;

typedef struct {
    int64_t start_time; // Microseconds
} rtt_ping_msg_t;

typedef struct
{
    int64_t left_ticks;
    int64_t right_ticks;
} encoder_ticks_t;

typedef struct
{
    int32_t left_wheel;
    int32_t right_wheel;
} velocity_msg_t;

// GENERAL MSG STRUCTURE

typedef enum {
    MSG_TYPE_COUNTER,         // Simple integer
    MSG_TYPE_RESET_CMD,       // Simple flag
    MSG_TYPE_COUNTER_STR,     // Dynamic string (Pointer)
    MSG_TYPE_RTT_PING,        // DelayTest
    MSG_TYPE_ENCODER_TICKS,   // Encoder ticks report
    MSG_TYPE_VELOCITY_COMMAND // Velocity command
} msg_type_t;


typedef struct {
    msg_type_t type;
    uint32_t payload_len;  // Length of the data pointed to
    void *payload;         // Pointer to data on the heap
} robot_msg_t;

#endif