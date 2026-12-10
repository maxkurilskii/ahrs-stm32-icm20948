from enum import IntEnum, auto
from dataclasses import dataclass
from src.communication.com_protocol_codes import MessageCode
from .keyboard_cmd_source import KeyBoardCommmands



class ControlCommands(IntEnum):
    HANDSHAKE           = auto()
    SET_REF_TIME        = auto()
    CHECK_DEVICE_STATUS = auto()
    START_QUAT_MEAS     = auto()
    STOP_QUAT_MEAS      = auto()
    START_CALIBRATE     = auto()
    STOP_CALIBRATE      = auto()
    SET_CALIB_DATA      = auto()


class ControlCmdState(IntEnum):
    PENDING  = auto()
    DONE     = auto()
    CANCELED = auto()


class ConnectionState(IntEnum):
    NOT_EST           = auto()
    ESTABLISHED       = auto()
    LOST              = auto()

    # SCALED_MEAS_RX    = auto()
    # CALIB_PARAM_TX    = auto()
    # QUAT_MEAS_RX      = auto()

class AppState(IntEnum):
    UNKNOWN                           = -1
    IDLE                              = auto()
    # REF_TIME_REQUEST_PENDING          = auto()
    # QUAT_STREAM_REQUEST_PENDING       = auto()
    QUAT_STREAM_ACTIVE                = auto()
    QUAT_STREAM_PAUSED                = auto()
    # CALIB_MEAS_ACQUISITION   = 4
    # CALIB_PARAM_ESTIMATION   = 5
    # CALIBRATE_REQUEST_PENDING         = auto()
    CALIBRATION                       = auto()


class DeviceState(IntEnum):
    IDLE                              = 0
    QUAT_STREAM_ACTIVE                = auto()
    QUAT_STREAM_PAUSED                = auto()
    # CALIBRATION                       = auto()


class AcknowledgeTimeoutError(Exception):
    pass


control_cmd_2_msg_code_mapper = {
        ControlCommands.HANDSHAKE:       MessageCode.HANDSHAKE,
        ControlCommands.SET_CALIB_DATA:  MessageCode.SET_CALIB_DATA,
        ControlCommands.CHECK_DEVICE_STATUS: MessageCode.CHECK_DEVICE_STATUS,
        ControlCommands.START_QUAT_MEAS: MessageCode.START_QUAT_MEAS,
        ControlCommands.STOP_QUAT_MEAS:  MessageCode.STOP_QUAT_MEAS,
        ControlCommands.SET_REF_TIME:    MessageCode.SET_REF_TIME,
        ControlCommands.START_CALIBRATE: MessageCode.START_CALIBRATE,
        ControlCommands.STOP_CALIBRATE:  MessageCode.STOP_CALIBRATE,
    }

keyboard_2_control_cmd_mapper = {
        KeyBoardCommmands.CHECK_DEVICE_STATUS:  ControlCommands.CHECK_DEVICE_STATUS,
        KeyBoardCommmands.START_QUAT_MEAS:      ControlCommands.START_QUAT_MEAS,
        KeyBoardCommmands.STOP_QUAT_MEAS:       ControlCommands.STOP_QUAT_MEAS,
        # KeyBoardCommmands.START_CALIBRATE:      ControlCommands.START_CALIBRATE,
        # KeyBoardCommmands.STOP_CALIBRATE:       ControlCommands.STOP_CALIBRATE,
        # KeyBoardCommmands.SET_CALIB_DATA:       ControlCommands.SET_CALIB_DATA
}

@dataclass
class PendingRequest:
    request_id: int
    control_cmd: ControlCommands
    # msg_code: MessageCode
    deadline: float

# @dataclass(frozen=True)
# class HostRequest: 
#     """Request message (command) from the HOST to STM32."""
#     request_id: int
#     control_cmd_val: int
