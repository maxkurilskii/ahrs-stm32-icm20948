#include "app.h"

static device_state_t dev_state = IDLE;

static inline void change_device_state(device_state_t new_state){
    dev_state = new_state;
}


posix_timestamp_t host_ref_time;
uint32_t stm_ref_us_ticks = 0;

/* Parsed request msg from host  */
message_instance_t host_req; 

/* Responce frame */
uint8_t resp_frame[MAX_FRAME_SIZE] = {};

/* imu control state*/
bool imu_running = false;

/* imu meas sample and sample cnt */
imu_sample_t imu_sample;
uint64_t imu_sample_cnt = 0;


void app_routine(void)
{
        
    LEDs_Init();
    USART3_Init();

    IMU20948_Init();
    Madgwick_Filter_Init();
    delay_ms(1000);

    USART3_Timer_Start();

    while (1) {
        /* ---------------------------------------------------------------- */
        //  CMD LISTENING PART  
        /* ---------------------------------------------------------------- */

        /* Check if new cmd has arrived */
        while (!rb_is_empty(&rx_ring_buffer)){
            // save app timestamp (need to save it as early as possible)
            // uint32_t app_tmp_time = usCounter;
            int n_available = rb_available(&rx_ring_buffer);
            if (n_available < 0)
                continue; // sanity case 
            
            for(int i = 0; i < n_available; i++){
                uint8_t data;
                rb_read_partial_data(&data, &rx_ring_buffer, 1);
                error_code_t err_code = parse_protocol_frame(&host_req, data);
                // not enough data - meaningfull msg is not ready yet 
                if (err_code == NOT_ENOUGH_DATA)
                    continue;
                
                if (!(err_code == NO_ERROR)){
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, err_code);
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                }

                else if (host_req.msg_code == HANDSHAKE){
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00);       
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                }

                else if (host_req.msg_code == SET_REF_TIME){
                    // skip first 3 bytes (uint16_t req_id and uint8_t control_cmd_val)
                    memcpy(host_ref_time.bytes, &host_req.payload[3], host_req.payload_len - 3); 
                    stm_ref_us_ticks = usCounter;
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00);       
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                }

                else if (host_req.msg_code == CHECK_DEVICE_STATUS){
                    uint8_t frame_len = encode_device_status(resp_frame, &host_req, dev_state);       
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                }

                else if (host_req.msg_code == START_QUAT_MEAS){
                    change_device_state(QUAT_STREAM_ACTIVE);
                    IMU_Timer_Start();
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00);       
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                }
                
                else if (host_req.msg_code == STOP_QUAT_MEAS){
                    change_device_state(QUAT_STREAM_PAUSED);
                    IMU_Timer_Stop();
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00);       
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                }

                else if (host_req.msg_code == START_CALIBRATE){
                    change_device_state(SCALED_MEAS_STREAM_ACTIVE);
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00);       
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                    // TODO:   
                    //  - init calibration: gyro + magnet + accel(?)
                    //  - transnmit back measurements during calibration
                    //  - transmit back resulted biases (?) to check validness of calculation
                }
            }
        }

        /* ---------------------------------------------------------------- */
        //  IMU CONTROL PART  
        /* ---------------------------------------------------------------- */

        // if (!imu_running)
        //     continue;

        // if (cur_spi_state == SPI_READY)
        // {
        //     cur_spi_state = SPI_READING;
        //     // save time in imu sample before taking measurements
        //     uint32_t elaped_us_ticks =  (usCounter - stm_ref_us_ticks);
        //     imu_sample.time_us = (uint64_t)elaped_us_ticks * SYS_TICK_PERIOD_US + host_ref_time.timestamp;        
        //     start_reading_imu_measurement();
        // }

        // if (cur_spi_state == SPI_DATA_READY)
        // {
        //     imu_scaled_meas_t *meas = get_imu_corrected_measurement();
        //     for (uint16_t i = 0; i < 3; i++){
        //         imu_sample.accel[i] = meas->s_accel[i];
        //         imu_sample.gyro[i] = meas->s_gyro[i];
        //         imu_sample.mag[i] = meas->s_mag[i];
        //     }

        //     imu_sample_cnt++;
        //     update_orientation(&imu_sample); // may take > 1-5 ms (?)
        //     cur_spi_state = SPI_FREE;
        // }

        // if ((imu_sample_cnt * TIM9_PERIOD_MS >= UART_TX_PERIOD_MS) &&
        //     (cur_usart3_tx_state == USART3_TX_FREE) && (cur_spi_state == SPI_FREE))
        // {
        //     imu_sample_cnt = 0;
        //     #if SEND_MODE == IMU_SCALED_MEAS
        //         transmit_imu_sample_usart3(&imu_sample);
        //     #elif SEND_MODE == EULER_ORIENTATION
        //         transmit_euler_orient_usart3(get_euler_orient_sample());
        //     #elif SEND_MODE == QUATERNION_ORIENTATION
        //         transmit_quater_orient_usart3(get_quater_orient_sample());
        //     #endif
        // }
    }
}
