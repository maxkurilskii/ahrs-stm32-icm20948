#include "data_prepr.h"

FusionAhrs ahrs;
FusionAhrsFlags ahrs_flags;

uint64_t fusion_time_us = 0;
bool first_update = true;

imu_euler_orient_t euler_buf; // not used yet !!! (needs seq_id)
    
imu_quater_sample_t quater_buf;

ImuMedianFilter imu_mdf;

static void mdf_reset(Median_3D_Filter *filter){
    memset(filter->buf, 0, sizeof(filter->buf));
    filter->next_index = 0;
    filter->valid_cnt = 0;
}

void imu_median_filter_init(void){
    mdf_reset(&imu_mdf.accel);
    imu_mdf.accel.size = MDF_WINDOW_SIZE;
    mdf_reset(&imu_mdf.gyro);
    imu_mdf.gyro.size = MDF_WINDOW_SIZE;
    mdf_reset(&imu_mdf.mag);
    imu_mdf.mag.size = MDF_WINDOW_SIZE;
}


void imu_median_filter_reset(void){
   mdf_reset(&imu_mdf.accel);
   mdf_reset(&imu_mdf.gyro);
   mdf_reset(&imu_mdf.mag);
}


static void mdf_push_sensor_data(Median_3D_Filter *filter, int16_t x, int16_t y, int16_t z)
{
    filter->buf[0][filter->next_index] = x;
    filter->buf[1][filter->next_index] = y;
    filter->buf[2][filter->next_index] = z;
    filter->next_index = (filter->next_index + 1) % filter->size;
    if(filter->valid_cnt < filter->size) 
        filter->valid_cnt++;
}

void imu_median_filter_push(imu_raw_meas_t *raw_meas)
{
    mdf_push_sensor_data(&imu_mdf.accel, raw_meas->r_accel[0], raw_meas->r_accel[1],raw_meas->r_accel[2]);
    mdf_push_sensor_data(&imu_mdf.gyro, raw_meas->r_gyro[0],raw_meas->r_gyro[1],  raw_meas->r_gyro[2]);
    mdf_push_sensor_data(&imu_mdf.mag, raw_meas->r_mag[0], raw_meas->r_mag[1], raw_meas->r_mag[2]);
}

/**
 * @brief Sorts mdf.buf in ascending order (insertion sort).
 * @note  O(n^2), stable. Index type is uint8_t, so mdf.size must not exceed 255.
 */
static void insert_sort_asc(int16_t *arr, uint8_t arr_len)
{
    for(uint8_t i = 1; i < arr_len; i++){
        int16_t x = arr[i];
        uint8_t j = i;
        while(j > 0 && x < arr[j - 1]){
            arr[j] = arr[j - 1]; 
            j--;
        }
        arr[j] = x;
    }
}


static bool mdf_get_one_sensor(Median_3D_Filter *filter, uint16_t *res_buf){
    
    // wait for filter window to be filled
    if (filter->valid_cnt < filter->size)
        return 0;

    uint8_t mid_ind = filter->valid_cnt / 2;

    for(uint8_t axis = 0; axis < 3; axis++){
        int16_t arr_tmp[filter->size] = {};
        memcpy(arr_tmp, filter->buf[axis], filter->valid_cnt * sizeof(int16_t));
        insert_sort_asc(arr_tmp, filter->size);
        if(filter->valid_cnt & 1) 
            res_buf[axis] = arr_tmp[mid_ind];
        else
            res_buf[axis] = (uint16_t)(((uint32_t)arr_tmp[mid_ind] + arr_tmp[mid_ind - 1]) * 0.5f);
    }

    return 1;
}

bool imu_median_filter_get_all_sensors(imu_raw_meas_t *input_raw_meas){

    // accel
    uint16_t res_buf[3] = {};
    if (!mdf_get_one_sensor(&imu_mdf.accel, res_buf)){
        return 0;
    }
    input_raw_meas->r_accel[0] = res_buf[0];
    input_raw_meas->r_accel[1] = res_buf[1];
    input_raw_meas->r_accel[2] = res_buf[2];
    // gyro
    if (!mdf_get_one_sensor(&imu_mdf.gyro, res_buf)){
        return 0;
    }
    input_raw_meas->r_gyro[0] = res_buf[0];
    input_raw_meas->r_gyro[1] = res_buf[1];
    input_raw_meas->r_gyro[2] = res_buf[2];
    // mag 
    if (!mdf_get_one_sensor(&imu_mdf.mag, res_buf)){
        return 0;
    }
    input_raw_meas->r_mag[0] = res_buf[0];
    input_raw_meas->r_mag[1] = res_buf[1];
    input_raw_meas->r_mag[2] = res_buf[2];
   
    return 1;
}

void madgwick_filter_init(void){
    /*Madgwick filter cfg*/
    FusionAhrsInitialise(&ahrs);
    FusionAhrsSettings settings = {
        .sampleRate = AHRS_SAMPLE_RATE,
        .convention = FusionConventionEnu, // FusionConventionEnu FusionConventionNwu FusionConventionNed,
        .gain = GAIN_BETA,
        .gyroscopeRange = 500.0f,
        .accelerationRejection = 20.0f,
        .magneticRejection = 20.0f,
        .rejectionTimeout = 5.0f
    };
    FusionAhrsSetSettings(&ahrs, &settings);
    
    // ahrs_flags = FusionAhrsGetFlags(&ahrs);
    // if (ahrs_flags.startup)
    //     set_led(LED1);
    // else
    //     reset_led(LED1);
    // 
    // if (ahrs_flags.overrangeRecovery)
    //     set_led(LED2);
    // else
    //     reset_led(LED2);
    // 
    // if (ahrs_flags.accelerationRecovery)
    //     set_led(LED3);
    // else
    //     reset_led(LED3);
}

void ahrs_update_orientation(imu_scaled_sample_t* meas){ 
    //Set real time delta in seconds
    if(first_update){
        first_update = false;
        FusionAhrsSetSamplePeriod(&ahrs, (1.0f  / AHRS_SAMPLE_RATE)); 
    }
    else{
        FusionAhrsSetSamplePeriod(&ahrs, (meas->data.time_us - fusion_time_us)*0.000001f);
    }
    fusion_time_us = meas->data.time_us; //copy

    FusionVector gyroscope = {
                        .axis.x = meas->data.gyro[0], 
                        .axis.y = meas->data.gyro[1], 
                        .axis.z =  meas->data.gyro[2]};
    FusionVector accelerometer = {
                        .axis.x = meas->data.accel[0], 
                        .axis.y = meas->data.accel[1], 
                        .axis.z = meas->data.accel[2]};

    FusionVector magnetometer = {
                        .axis.x = meas->data.mag[0], 
                        .axis.y = meas->data.mag[1],
                        .axis.z = meas->data.mag[2]};
    FusionAhrsUpdate(&ahrs, gyroscope, accelerometer, magnetometer);

    //FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer);

    // ahrs_flags = FusionAhrsGetFlags(&ahrs);
    // if (ahrs_flags.startup)
    //     set_led(LED1);
    // else
    //     reset_led(LED1);
    //
    // if (ahrs_flags.overrangeRecovery)
    //     set_led(LED2);
    // else
    //     reset_led(LED2);
    // //
    // if (ahrs_flags.accelerationRecovery)
    //         set_led(LED3);
    // else
    //     reset_led(LED3);
}


imu_euler_orient_t* get_euler_orient_sample(void){
    // Convertion from quaternion to euler angle 
    const FusionEuler euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs));
    euler_buf.roll = euler.angle.roll;
    euler_buf.pitch = euler.angle.pitch;
    euler_buf.yaw = euler.angle.yaw;
    euler_buf.time_us = fusion_time_us;
    return &euler_buf;
}

imu_quater_sample_t* get_quater_orient_sample(void){
    const FusionQuaternion q = FusionAhrsGetQuaternion(&ahrs);
    
    quater_buf.quat.w = q.element.w;
    quater_buf.quat.x = q.element.x;
    quater_buf.quat.y = q.element.y;
    quater_buf.quat.z = q.element.z;
    quater_buf.quat.time_us = fusion_time_us;

    // update seq_id 
    quater_buf.quat.seq_id++;

    return &quater_buf;
}

void reset_ahrs()
{
    memset(quater_buf.bytearr, 0, sizeof(quater_buf));
}




