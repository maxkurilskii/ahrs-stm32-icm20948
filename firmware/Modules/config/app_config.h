#ifndef APP_CONFIG
#define APP_CONFIG

/*-------------------------------------------------------------- */
//                   LSM20948 driver settings            
/*-------------------------------------------------------------- */
#define IMU_MEAS_RATE 100 // Hz 
#define IMU_MEAS_PERIOD_MS  (1000 / (IMU_MEAS_RATE))

// calibration settings 
#define EXECUTE_CALIB           1 //or 0
#define GYRO_CALIB_MEAS_NUMBER  1000

// raw meas filter (median)
#define MDF_WINDOW_SIZE  5 // temp equal for all sensors 

/*-------------------------------------------------------------- */
//                        AHRS Filtration  
/*-------------------------------------------------------------- */
#define AHRS_SAMPLE_RATE  100 // Hz
#define AHRS_SAMPLE_PERIOD_MS  (1000 / (AHRS_SAMPLE_RATE))
// ahrs sample rate depends on imu meas rate and have computation load: 
// 1) should be > 0 and <= imu sample rate
// 2) ahrs calculation takes 1-5 ms -> update rate max ~ 200 Hz 
#define AHRS_THRES_MEAS_COUNT   ((AHRS_SAMPLE_PERIOD_MS) / (IMU_MEAS_PERIOD_MS))   
#define GAIN_BETA   1.2f   // gain or beta coef in ahrs


/*-------------------------------------------------------------- */
//                      Communication settings                    
/*-------------------------------------------------------------- */
// Note: temporary equal
#define STREAM_SAMPLE_RATE AHRS_SAMPLE_RATE // Hz  
#define STREAM_SAMPLE_PERIOD_MS  (1000 / (STREAM_SAMPLE_RATE))
// TX sample rate depends on imu meas rate and 
// capacity of tx ring buf, uart frame transmit time, ahrs calculations ... : 
// 1) should be > 0 and <= imu sample rate
// 2) ahrs calculation takes 1-5 ms -> update rate max ~ 200 Hz 
// 3) with uart 115200 b/s and max frame size = 100 (rb max size) -> ~10 ms per tx (100 Hz) 
#define STREAM_THRES_MEAS_COUNT   ((STREAM_SAMPLE_PERIOD_MS) / (IMU_MEAS_PERIOD_MS))   


bool validate_config();

#endif