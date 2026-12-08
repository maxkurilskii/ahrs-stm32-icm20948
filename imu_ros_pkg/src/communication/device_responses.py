from dataclasses import dataclass, field
from typing import List, Union, Optional, Tuple, Protocol
from src.communication.com_protocol_codes import MessageCode


@dataclass(frozen=True)
class AcknowledgeResponse: 
    """Acknowledge message from the STM32."""
    msg_code: MessageCode # can be either ACK or NACK
    request_id: int
    control_cmd_val: int
    error_code: int
    # is_updated: bool = field(default=False)

@dataclass(frozen=True)
class StatusResponse: 
    """Device status message from the STM32."""
    msg_code: MessageCode # can be only DEVICE_STATUS_RESPONCE
    request_id: int
    control_cmd_val: int
    error_code: int
    dev_state_val: int # temporary is the same meaning as AppState, except UNKNOWN


@dataclass(frozen=True)
class QuaternionMeasResponse:
    """Quaternion orientation measurement received from the STM32."""
    # start(1) + cmd(1) + len(1) + data(24) + crc(2) 
    w: float
    x: float
    y: float
    z: float
    timestamp: int

@dataclass(frozen=True)
class ImuScaledMeasResponse:    
    """Scaled accelerometer, gyroscope and magnetometer measurement."""
    # start(1) + cmd(1) + len(1) + data(44) + crc(2)    
    accel_meas: Tuple[float, float, float]
    gyro_meas:  Tuple[float, float, float]
    mag_meas:   Tuple[float, float, float]
    timestamp:  int
    

@dataclass(frozen=True)
class ImuEulerMeasResponse: 
    """Euler-angle measurement received from the STM32."""
    #start(1) + cmd(1) + len(1) + data(20) + crc(2)      
    roll: float
    pitch: float
    yaw:  float
    timestamp: int


# @dataclass(frozen=True)
# class TelemetryResponce:
#     timestamp: int
#     data: Union[QuaternionMsgResponse, ImuScaledMeasResponse]


# @dataclass(frozen=True)
# class DeviceResponce: # payload of msg/frame
#     """Responce message from the STM32."""
#     request_id: int # 2 bytes
#     control_cmd_val: int # 1 byte
#     status: int # ACK or NACK (1 byte)
#     error_code: int  # 1 byte
#     body: Optional[bytes] # content of body depends on request (control command)  
