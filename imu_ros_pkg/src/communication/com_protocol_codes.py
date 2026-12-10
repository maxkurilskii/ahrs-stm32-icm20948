from enum import Enum, IntEnum, auto

PROTOTOL_START_BYTE  = 0x23 #b'\x23' or b'#'(35)

class MessageCode(IntEnum):
    """Message identifiers used by the STM32 UART protocol."""
    # HOST -> STM32: requests
    CHECK_DEVICE_STATUS = 0x08
    HANDSHAKE           = 0x09
    SET_REF_TIME        = 0x10      # Set reference time based on host posix timestamp 
    START_QUAT_MEAS     = 0x11      # Start quat measuring command
    STOP_QUAT_MEAS      = 0x12      # Stop quat measuring command
    START_CALIBRATE     = 0x13      # Start streaming imu scaled measurements command
    STOP_CALIBRATE      = 0x14      # Stop streaming imu scaled measurements command
    SET_CALIB_DATA      = 0x15      # Send calibration parameters for magnetometer

    # STM32 -> HOST: responses
    ACK                 = 0x16
    NACK                = 0x17
    DEVICE_STATUS       = 0x18

    # STM32 -> HOST: telemetry
    IMU_SCALED_MEAS     = 0x42
    QUAT_MEAS           = 0x43

    # STM32 -> HOST: requests
    # HEARTBEAT         = 0x20

# dict for correspondence of msg code and payload length (data len) byte
MsgCodePayloadDict = {
    # MessageCode.START_QUAT_MEAS.value:  46,
    MessageCode.HANDSHAKE.value:            4, 
    MessageCode.SET_REF_TIME.value:         4,
    MessageCode.CHECK_DEVICE_STATUS.value:  4,
    MessageCode.DEVICE_STATUS.value:        4,
    MessageCode.START_QUAT_MEAS.value:      4,
    MessageCode.STOP_QUAT_MEAS.value:       4, 
    MessageCode.ACK.value:                  4,
    MessageCode.NACK.value:                 4,
    # MessageCode.ERROR_STATUS.value:       8,
    # MessageCode.START_CALIBRATE.value:    8,
    # MessageCode.STOP_CALIBRATE.value:     1,
    # MessageCode.SET_CALIB_DATA.value:     1
}

class ErrorCode(Enum):
    """Error codes used to report UART protocol errors."""

    NO_ERROR       = 0x00
    INC_START_BYTE = 0x01
    INC_MSG_CODE   = 0x02
    INC_DATA_LEN   = 0x03
    INC_CRC        = 0x04
    INC_FRAME_LEN  = 0x05
    