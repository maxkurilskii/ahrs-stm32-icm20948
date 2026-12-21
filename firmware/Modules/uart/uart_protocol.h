#ifndef UART_PARSER_H
#define UART_PARSER_H

#include "common.h"
#include "crc16.h"
#include "uart_driver.h"

/* -------------------------- PROTOCOL FRAME STRUCTURE -----------------------------*/
// | START BYTE | MSG_CODE BYTE | DATA LEN BYTE | ... DATA BYTES ... | CRC_H | CRC_L | 

#define PROTOCOL_START_BYTE     0x23            // 35 or b'#'
#define MAX_FRAME_SIZE          RX_BUF_SIZE
#define MIN_FRAME_SIZE          6               // Min 1 byte for data field (in some status msgs will be ignored) 

typedef enum{
    // HOST -> STM32: requests
    CHECK_DEVICE_STATUS = 0x08,
    HANDSHAKE           = 0x09,
    SET_REF_TIME        = 0x10,      // Set reference time based on host posix timestamp 
    START_QUAT_MEAS     = 0x11,      // Start quat measuring command
    STOP_QUAT_MEAS      = 0x12,      // Stop quat measuring command
    START_CALIBRATE     = 0x13,      // Start streaming imu scaled measurements command
    STOP_CALIBRATE      = 0x14,      // Stop streaming imu scaled measurements command
    SET_CALIB_DATA      = 0x15,      // Send calibration parameters for magnetometer

    // STM32 -> HOST: responses
    ACK                 = 0x16,
    NACK                = 0x17,
    DEVICE_STATUS       = 0x18,

    // STM32 -> HOST: telemetry
    IMU_SCALED_MEAS     = 0x42,
    QUAT_MEAS           = 0x43

    // STM32 -> HOST: requests
    // HEARTBEAT         = 0x20

} message_code_t;

typedef enum{
    NO_ERROR,           // 0 used as acknowledge msg (tests)
    INC_START_BYTE,
    INC_MSG_CODE,
    INC_DATA_LEN,
    INC_CRC,
    INC_FRAME_LEN,
    INC_FRAME_CASE,
    NOT_ENOUGH_DATA
} error_code_t;

typedef enum{
    WAIT_START_BYTE,
    WAIT_MSG_CODE,
    WAIT_DATA_LEN,
    WAIT_DATA,
    WAIT_CRC_H,
    WAIT_CRC_L
}ParseState;


typedef struct{
    uint8_t payload[MAX_FRAME_SIZE - 5];
    message_code_t msg_code;
    uint8_t payload_len;
}PayloadInstance;

typedef struct{
    message_code_t msg_code;
    uint8_t payload[MAX_FRAME_SIZE - 5];
    uint8_t payload_len;
} message_instance_t;

bool is_valid_request_msg_code(message_code_t v);
error_code_t parse_protocol_frame(message_instance_t *host_request, uint8_t data);

void encode_protocol_frame(uint8_t *frame, uint8_t *payload, message_code_t msg_code, uint8_t payload_len);
uint8_t encode_ack(uint8_t* resp_frame, message_instance_t *host_req, error_code_t err_code);
// uint8_t encode_nack(uint8_t* resp_frame, message_instance_t *host_req, error_code_t err_code);
uint8_t encode_device_status(uint8_t* resp_frame, message_instance_t *host_req, uint8_t dev_state);

#endif