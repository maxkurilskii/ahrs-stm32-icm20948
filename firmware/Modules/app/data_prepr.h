#ifndef FILTER_PROCES_H
#define FILTER_PROCES_H

#include "common.h"
#include "app_config.h"
#include "ism20948_driver.h"
#include "led_unit.h"
#include "Fusion.h"



#define MIN(x,y) (((x) < (y)) ? (x) : (y))  

void madgwick_filter_init(void);
void ahrs_update_orientation(imu_scaled_sample_t* meas);
imu_euler_orient_t* get_euler_orient_sample(void);
imu_quater_sample_t* get_quater_orient_sample(void);

typedef struct{
    int16_t buf[3][MDF_WINDOW_SIZE];
    uint8_t size;
    uint8_t next_index;
    uint8_t valid_cnt; // not all values are valid from the start (buffer is not filled)

} Median_3D_Filter;


typedef struct {
    Median_3D_Filter accel;
    Median_3D_Filter gyro;
    Median_3D_Filter mag;
} ImuMedianFilter;

void imu_median_filter_reset(void);
void imu_median_filter_init(void);
void imu_median_filter_push(imu_raw_meas_t *raw_meas);
bool imu_median_filter_get_all_sensors(imu_raw_meas_t *input_raw_meas);


#endif