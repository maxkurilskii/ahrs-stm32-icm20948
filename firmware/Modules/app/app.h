#ifndef APP_H
#define APP_H

#include "common.h"
#include "led_unit.h"
#include "uart_driver.h"
#include "uart_protocol.h"
#include "ism20948_driver.h"
#include "data_prepr.h"

#define IMU_RAW_MEAS                0
#define IMU_SCALED_MEAS             1
#define EULER_ORIENTATION           2
#define QUATERNION_ORIENTATION      3    

#define SEND_MODE   IMU_SCALED_MEAS


typedef enum{
    IDLE = 0,
    QUAT_STREAM_ACTIVE = 1,
    QUAT_STREAM_PAUSED = 2,
    SCALED_MEAS_STREAM_ACTIVE = 3
    // CALIBRATION = 4,
} device_state_t;



typedef union{
    uint8_t  bytes[8];
    uint64_t timestamp;
} posix_timestamp_t;


void app_routine(void);

#endif