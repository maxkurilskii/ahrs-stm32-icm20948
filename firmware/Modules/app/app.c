#include "app.h"

static device_state_t dev_state = IDLE;

static inline void change_device_state(device_state_t new_state){
    dev_state = new_state;
}

static void imu_main_handler();
static void communication_main_hanlder();

/* Timestamp anchoring variables */
posix_timestamp_t host_ref_time;
uint32_t stm_ref_us_ticks = 0;

/* Ahrs and stream tx manual update vriables (not by timer interrupt) */
uint32_t ahrs_upd_time_us; 
uint32_t stream_tx_time_us; 
// uint32_t meas_tick;

/* Parsed request msg from host  */
message_instance_t host_req; 

/* Responce frame to host */
uint8_t resp_frame[MAX_FRAME_SIZE] = {};

/* imu control state*/
bool imu_running = false;

/* imu meas sample */
imu_scaled_sample_t imu_scaled_sample;
imu_raw_meas_t filtered_raw_meas;


void app_routine(void)
{
    LEDs_Init();
    USART3_Init();


    if (!IMU_Driver_Init()){
        return;
    }

    madgwick_filter_init();
    imu_median_filter_init();
    delay_ms(1000);

    USART3_Timer_Start();

    while (1) {
        /* ---------------------------------------------------------------- */
        //  CMD LISTENING PART  
        /* ---------------------------------------------------------------- */
        communication_main_hanlder(); // controls dev_state 

        /* ---------------------------------------------------------------- */
        //  IMU CONTROL PART  
        /* ---------------------------------------------------------------- */
        if (dev_state == QUAT_STREAM_ACTIVE)
            imu_main_handler();
    }
}


static void imu_main_handler()
{
        if (cur_spi_state == SPI_READY)
        {
            cur_spi_state = SPI_READING;

            // save time in imu sample before taking measurements
            uint32_t elaped_us_ticks =  (usCounter - stm_ref_us_ticks);
            imu_scaled_sample.data.time_us = (uint64_t)elaped_us_ticks * SYS_TICK_PERIOD_US + host_ref_time.timestamp;        
            start_reading_imu_measurement();
        }

        if (cur_spi_state == SPI_DATA_READY)
        {
            imu_median_filter_push(get_imu_raw_measurement());
            if (imu_median_filter_get_all_sensors(&filtered_raw_meas)){
                imu_scaled_meas_t filtered_scaled_meas;
                convert_raw_to_scaled_meas(&filtered_raw_meas, &filtered_scaled_meas);
                correct_imu_scaled_measurement(&filtered_scaled_meas);

                for (uint8_t i = 0; i < 3; i++){
                    imu_scaled_sample.data.accel[i] = filtered_scaled_meas.s_accel[i];
                    imu_scaled_sample.data.gyro[i] = filtered_scaled_meas.s_gyro[i];
                    imu_scaled_sample.data.mag[i] = filtered_scaled_meas.s_mag[i];
                }

                imu_scaled_sample.data.seq_id++;
            }

            // NOTE: AHRS updates depend on telemetry STREAM temporary !  
            // keep ahrs sample rate using counter 
            if ((imu_scaled_sample.data.time_us - ahrs_upd_time_us) * 1000 >= AHRS_SAMPLE_PERIOD_MS){  
                ahrs_upd_time_us = imu_scaled_sample.data.time_us;
                ahrs_update_orientation(&imu_scaled_sample); // may take > 1-5 ms (?)
            }
            
            // keep telemetry rate using counter 
            // if ((imu_scaled_sample.data.time_us - stream_tx_time_us) * 1000 >= STREAM_SAMPLE_PERIOD_MS){ 
            //     stream_tx_time_us = imu_scaled_sample.data.time_us;
            //     if (dev_state == QUAT_STREAM_ACTIVE){
            //         ahrs_update_orientation(&imu_scaled_sample);
            //         imu_quater_sample_t q = get_quater_orient_sample();
            //         if(!UartWrite_2_TxRingBuffer(q.bytearr, QUATER_SAMPLE_SIZE))
            //             set_led(LED3);
            //     } else if (dev_state == SCALED_MEAS_STREAM_ACTIVE){
            //         if(!UartWrite_2_TxRingBuffer(q.bytearr, QUATER_SAMPLE_SIZE))
            //             set_led(LED3);
            //     }
            //     imu_scaled_sample.data.seq_id++;
            // }
            
            // NOTE: don't free spi until all calculation are done (otherwise race cond is possible)
            cur_spi_state = SPI_FREE;
        }

}

static void communication_main_hanlder()
{
        /* Check if new cmd has arrived */
        while (!rb_is_empty(&rx_ring_buffer)){
            // save app timestamp (need to save it as early as possible)
            // uint32_t app_tmp_time = usCounter;
            int n_available = rb_available(&rx_ring_buffer);
            
            if (n_available <= 0) return; // assert

            // process received stream byte by byte
            for(int i = 0; i < n_available; i++){
                uint8_t data, n_read;
                n_read = rb_read_partial_data(&data, &rx_ring_buffer, 1);

                if (n_read == 0) continue;  // assert 
                error_code_t err_code = parse_protocol_frame(&host_req, data);
                // not enough data to collect meaningfull frame 
                if (err_code == NOT_ENOUGH_DATA)
                    continue;
                
                // error code != 0 -> incorrect rx data or parse failure -> return NACK to host
                if (!(err_code == NO_ERROR)){
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, err_code);
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len))
                        set_led(LED3);
                }

                else if (host_req.msg_code == HANDSHAKE){
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00); // return ACK     
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len))
                        set_led(LED3);
                }

                else if (host_req.msg_code == SET_REF_TIME){
                    // skip first 3 bytes (uint16_t req_id and uint8_t control_cmd_val)
                    memcpy(host_ref_time.bytes, &host_req.payload[3], host_req.payload_len - 3); 
                    stm_ref_us_ticks = usCounter;
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00); // return ACK     
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len))
                        set_led(LED3);
                }

                else if (host_req.msg_code == CHECK_DEVICE_STATUS){
                    uint8_t frame_len = encode_device_status(resp_frame, &host_req, dev_state); // return DEVICE_STATUS      
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len))
                        set_led(LED3);
                }

                else if (host_req.msg_code == START_QUAT_MEAS){
                    change_device_state(QUAT_STREAM_ACTIVE);
                    IMU_Timer_Start();
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00); // return ACK     
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len))
                        set_led(LED3);
                }
                
                else if (host_req.msg_code == STOP_QUAT_MEAS){
                    change_device_state(QUAT_STREAM_PAUSED);
                    IMU_Timer_Stop();
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00); // return ACK       
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len))
                        set_led(LED3);
                }

                else if (host_req.msg_code == START_CALIBRATE){
                    change_device_state(SCALED_MEAS_STREAM_ACTIVE);
                    uint8_t frame_len = encode_ack(resp_frame, &host_req, 0x00); // return ACK      
                    if (!UartWrite_2_TxRingBuffer(resp_frame, frame_len)){
                        set_led(LED3);
                    }
                    // TODO:   
                    //  - reset tx rb (calibration may be launched after quat stream)
                    //  - init calibration: gyro + magnet + accel(?)
                    //  - transnmit back measurements during calibration
                    //  - transmit back resulted biases (?) to check validness of calculation
                }
            }
        }
}