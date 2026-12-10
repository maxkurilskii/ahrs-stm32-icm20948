import sys
from pathlib import Path
import threading
from queue import Queue, Empty, Full
from enum import Enum, IntEnum, auto
import serial
import time
from typing import Union, Optional

from src.app_control.app_fsm import (ControlCommands, ControlCmdState,
                                ConnectionState, AppState,  DeviceState,
                                PendingRequest,
                                control_cmd_2_msg_code_mapper, 
                                keyboard_2_control_cmd_mapper)

from src.communication.com_protocol_codes import MessageCode, ErrorCode

from src.communication.device_responses import  (AcknowledgeResponse,
                                                StatusResponse)

from src.app_control.rx_worker import RxMsgHandlerThread
# from calib_worker import CalibrationHandlerThread

from src.communication.serial_handler import MsgCommunicator
# from src.measlog.imu_csv_logger import ImuLogger
from src.app_control.keyboard_cmd_source import KeyboardListener, KeyBoardCommmands


class ApplicationManager(threading.Thread):
    def __init__(self,
                transport: MsgCommunicator,
                man_queue: Queue,
                man_queue_timeout: Union[int, float],
                request_table: dict,
                request_timeout: Union[int, float],
                stop_event: threading.Event):
        
        super().__init__(name="AppThread", daemon=True)

        self.transport = transport
        self.man_queue = man_queue
        self.man_queue_timeout = man_queue_timeout
        self._stop_event = stop_event 

        self._request_id = 0
        self._request_table = request_table
        self._request_timeout = request_timeout
        self._resp_error_cntr = 0
        self._max_resp_errors = 3

        self._cntrl_cmd_state: Optional[ControlCmdState] = ControlCmdState.DONE
        self._app_state = AppState.IDLE 
        # self._app_lock = threading.Lock()
        self._conn_state = ConnectionState.NOT_EST
        self._connect_tries = 2
        # self._connection_wait_time = 2
        self._app_unknown_counter = 0
        self._app_unknown_limit = 2 # 2 / self.man_queue_timeout 

        self._kb_thread = KeyboardListener(man_queue)

        self.ref_time_us = None

  
    def run(self):
        self._init_procedure()
        while not self._stop_event.is_set() and self._conn_state is ConnectionState.ESTABLISHED:
            try:
                # --------------------------------------------------------------
                # Handle UNKNOW app state in 'non-blocking' mode 
                # (only ESC keyboard cmd is allowed) 
                # --------------------------------------------------------------
                if self._app_state is AppState.UNKNOWN: # or check_status_timeout
                    self._app_unknown_counter += 1 # resets to zero in change_app_state() method
                    if self._app_unknown_counter > self._app_unknown_limit:
                        self._conn_state = ConnectionState.LOST
                        print("Unknown application timeout exceeded\n", end='')
                        return
                    self.check_device_status() # should be non-blocking!

                task: Union[KeyBoardCommmands, AcknowledgeResponse, StatusResponse] = self.man_queue.get(timeout = self.man_queue_timeout)
                if not isinstance(task, (AcknowledgeResponse, KeyBoardCommmands, StatusResponse)):
                    raise TypeError(f"Get wrong command type! Expected AcknowledgeResponse or KeyBoardCommmands or StatusResponse")
                
                if isinstance(task, (AcknowledgeResponse, StatusResponse)):
                    self.handle_response(task)
                elif isinstance(task, KeyBoardCommmands):
                    self.handle_keyboard_command(task)
                else:
                    raise TypeError(f"Unexpected queue item: {type(task)}")

            except serial.SerialException as e:
                print(f"({self.name}): UART TX failed - {e}\n", end='')
                # self._conn_state = ConnectionState.LOST
                # self._app_state = AppState.UNKNOWN
                print(f"({self.name}). Closing application ... \n", end='')
                self._stop_event.set()
                return
                
            except Empty:
                pass
                # print(f"{self.name}: Cmd queue is empty for too long") #log debug
            # --------------------------------------------------------------
            # Check pending requests
            # --------------------------------------------------------------
            self.check_pending_requests()
            

    def _init_procedure(self):
        # Establish connection firstly
        while (not self._stop_event.is_set() 
               and self._conn_state != ConnectionState.ESTABLISHED 
               and self._connect_tries > 0):
            
            print("Establishing connection ...")
            self.establish_connection()
            if self._conn_state != ConnectionState.ESTABLISHED:
                self._connect_tries -= 1

        if self._conn_state != ConnectionState.ESTABLISHED:
            print("Device is not responding. Bye-bye\n",end='')
            return
        
        self._reset_connection_stats()

        # Initialize reference time
        while (not self._stop_event.is_set() 
                and self._connect_tries > 0
                and self.ref_time_us == None):
            
            print("Setting reference time on STM...\n",end='')
            self.set_reference_time()
            if self.ref_time_us == None:
                self._connect_tries -= 1

        if self.ref_time_us is None:
            print("Failed to initialize reference time\n",end='')
            self._conn_state = ConnectionState.NOT_EST
            return
            
        self._reset_connection_stats()

        self._app_state = AppState.UNKNOWN

        # Start keyboard thread
        try:
            self._kb_thread.start() # blocking
            print("Keyboard listener thread activated\n",end='')
        except Exception as e:
            print(f"Keyboard thread starting error: {e}\n", end='')
            raise

    def _reset_connection_stats(self):
        self._connect_tries = 2
        self._resp_error_cntr = 0

    def stop_keyboard_listener(self):
        if self._kb_thread is not None:
            self._kb_thread.stop()
            print("Keybord listener thread stopped\n", end='')

    def check_pending_requests(self):
        for request_id, request in list(self._request_table.items()):
            if time.monotonic() >= request.deadline:
                print(f"Request {request_id} - {request.control_cmd.name} timeout!\n",end='')
                self._cancel_request(request)
                self._update_response_errors()
                self._app_state = AppState.UNKNOWN
 
                # if request.control_cmd == ControlCommands.STOP_CALIBRATE:
                    #  TODO: writing to file should be stopped !
                    # may be with blocking + gui info
                    # pass
                # request["try_count"] -= 1
                # if request["try_count"] == 0:
                #     print("Max try count exceeded!") # log critical
                #     self.pending_requests.pop(request_id)
    
    def check_device_status(self):
        if self._cntrl_cmd_state is ControlCmdState.PENDING:
            return
        print("Device status unknown. Fetching ...\n", end='')
        self.handle_request(ControlCommands.CHECK_DEVICE_STATUS)
        

    def handle_keyboard_command(self, kb_cmd: KeyBoardCommmands):
        # Process most priority keyboard cmd
        if kb_cmd == KeyBoardCommmands.SHUTDOWN:
            print("ESC pressed. App exitting ...\n", end='')
            self._stop_event.set()
            return
        
        # Skip other keyboard cmds while app_state is UNKNOWN
        if self._app_state is AppState.UNKNOWN:
            print("CMD skipped! Waiting for device status response ...\n", end='')
            return

        # Skip other keyboard cmds until last call is received or expired
        if self._cntrl_cmd_state is ControlCmdState.PENDING:
            print("CMD skipped! Waiting for acknowledge from last control command ...\n", end='')
            return
        
        elif kb_cmd == KeyBoardCommmands.CHECK_DEVICE_STATUS:
            if self._app_state in [AppState.IDLE, 
                                #    AppState.QUAT_STREAM_ACTIVE, # TODO: for simplicity not impl yet
                                   AppState.QUAT_STREAM_PAUSED]:
                self.handle_request(ControlCommands.CHECK_DEVICE_STATUS)
            else:
                print(f"Can't request device status in {self._app_state}\n", end='')
        

        elif kb_cmd == KeyBoardCommmands.START_QUAT_MEAS:
            if self._app_state not in (AppState.IDLE, AppState.QUAT_STREAM_PAUSED):
                print(f"Cannot start quaternion stream in {self._app_state.name}\n", end='')
                return
            if (control_cmd := self._get_matching_control_cmd(kb_cmd)) is not None:
                self.handle_request(control_cmd)

        elif kb_cmd == KeyBoardCommmands.STOP_QUAT_MEAS:
            if self._app_state != AppState.QUAT_STREAM_ACTIVE:
                print("Quat stream is not active!\n", end='') 
                return
            if (control_cmd := self._get_matching_control_cmd(kb_cmd)) is not None:
                self.handle_request(control_cmd)

        # elif cmd == ControlCommands.START_CALIBRATE:
        #     if self._app_state not in [AppState.IDLE, AppState.QUAT_STREAM_PAUSED]:
        #         print("Calibration can't be started")
        #         return
        #     self._request_id += 1
        #     self.handle_request(cmd, self._request_id)

        # elif cmd == ControlCommands.STOP_CALIBRATE:
        #     if self._app_state != AppState.CALIBRATION:
        #         print("Calibration is not active!")
        #         return
        #     self._request_id += 1
        #     self.handle_request(cmd, self._request_id)

    def handle_request(self, cmd: ControlCommands, payload = None):
        msg_code = self._get_matching_msg_code(cmd)
        if msg_code is None:
            raise ValueError(f"Unsupported command: {cmd}")
        
        req_id = (self._request_id + 1) & 0xFFFF
        if req_id == 0:
            req_id = 1
        request = PendingRequest(req_id, cmd,
                                    deadline= time.monotonic() +  self._request_timeout)
        # Register request BEFORE transmission.
        if req_id in self._request_table:
            raise ValueError(f"Request ID {req_id} already exists")
        self._request_table[req_id] = request
        self._cntrl_cmd_state = ControlCmdState.PENDING
        self._request_id = req_id
        # self._response_updated = False
        try:
            if payload:
                self.transport.write_package(msg_code.value, 
                    req_id.to_bytes(2, 'little') + cmd.value.to_bytes(1, 'little') + payload)
            else:
                self.transport.write_package(msg_code.value, 
                    req_id.to_bytes(2, 'little') + cmd.value.to_bytes(1, 'little')) 
        except serial.SerialException:
            self._request_table.pop(req_id, None)
            self._cntrl_cmd_state = ControlCmdState.CANCELED
            raise

    def _get_matching_control_cmd(self, keyboard_cmd) -> Optional[ControlCommands]:
        res = keyboard_2_control_cmd_mapper.get(keyboard_cmd, None)
        if not res:
            print("Keyboard command doesn't match the control command\n", end='')
        return res 
    
    def _get_matching_msg_code(self, control_cmd):
        res = control_cmd_2_msg_code_mapper.get(control_cmd, None)
        if not res:
            print("Control command doesn't match the msg code\n", end='')
        return res 

    
    def handle_response(self, response: Union[AcknowledgeResponse, StatusResponse]) -> Union[AcknowledgeResponse, StatusResponse, None]: 

        req: Optional[PendingRequest] = self._request_table.get(response.request_id, None)
        if req is None:
            print(f"Unknown or expired request ID: {response.request_id}, msg code: {response.msg_code}\n", end='')
            # self._update_response_errors()
            # self._app_state = AppState.UNKNOWN
            return None
        
        if response.control_cmd_val != req.control_cmd.value:
            print(f"response control cmd didn't match pending control cmd. Received: {response.request_id}, {response.msg_code}\n", end = '')
            self._update_response_errors()
            return None

        if isinstance(response, AcknowledgeResponse) and response.msg_code == MessageCode.NACK:
            print(f"Request NOT accepted (NACK): {req.control_cmd.name}\n", end='')
            # IF NACK is received -> connection is stable -> there may be stm-side failures
            # print(f"Control command {req.control_cmd.name} is canceled\n", end='')
            self._cntrl_cmd_state = ControlCmdState.CANCELED
            self.handle_not_ack_response(response)
        
        elif isinstance(response, AcknowledgeResponse) and response.msg_code == MessageCode.ACK: 
            print(f"Request accepted (ACK): {req.control_cmd.name}\n", end='')
            self._cntrl_cmd_state = ControlCmdState.DONE
            self.handle_ack_response(response)
        
        elif isinstance(response, StatusResponse) and response.msg_code == MessageCode.DEVICE_STATUS: 
            print(f"Request accepted (DEV_STATUS): {req.control_cmd.name}\n", end='')
            self._cntrl_cmd_state = ControlCmdState.DONE
            self.handle_device_status_response(response)
        else:
            print(f"Not valid msg code in response\n", end='')
            self._update_response_errors()
            return None
        
        # Remove completed request
        self._request_table.pop(req.request_id, None)
        # Reset accumulated response errors 
        self._resp_error_cntr = 0
        return response

    
    def handle_not_ack_response(self, response: AcknowledgeResponse):
        # log_error_code
        # if (response.control_cmd_val == ControlCommands.STOP_QUAT_MEAS.value 
        #     and self._app_state is AppState.QUAT_STREAM_ACTIVE):
        #     # self._app_state = AppState.UNKNOWN
        #     self._update_response_errors()

        if response.error_code_val == ErrorCode.INC_CRC.value:
            print("Incorrect CRC")
        ...

        # if (resp.control_cmd_val == ControlCommands.STOP_CALIBRATE.value 
        #     and self._app_state is AppState.CALIBRATION):
        #     self._app_state = AppState.UNKNOWN
        #     # NOTE: if calib is on STM it is important to stop in this state
        #     # self.stop_calibration()
        #     self._update_response_errors()
        #     return
    
    def handle_ack_response(self, response: AcknowledgeResponse):
        control_cmd = ControlCommands(response.control_cmd_val)
        if control_cmd in [ControlCommands.HANDSHAKE, ControlCommands.SET_REF_TIME]:
            self._app_state = AppState.IDLE
             
        elif control_cmd == ControlCommands.START_QUAT_MEAS:
            # self._conn_state = ConnectionState.QUAT_MEAS_RX
            self._app_state = AppState.QUAT_STREAM_ACTIVE

        elif control_cmd == ControlCommands.STOP_QUAT_MEAS:
            # self._conn_state = ConnectionState.QUAT_MEAS_RX
            # self._app_state = AppState.QUAT_STREAM_PAUSED
            self._app_state = AppState.IDLE

    def handle_device_status_response(self, response: StatusResponse):
        # self.log_device_status(response.dev_state)
        # NOTE: dev_state can not be UNKNOWN !
        try: 
            dev_state = DeviceState(response.dev_state_val)
        except ValueError:
            print(f"Device state unknown: {response.dev_state_val}\n", end='')
            self._app_state = AppState.UNKNOWN
            self._update_response_errors()
            return
        else:
            self._app_state = dev_state
            self._app_unknown_counter = 0

    def _update_response_errors(self):
        self._resp_error_cntr += 1
        if self._resp_error_cntr >= self._max_resp_errors:
            # Exiting on first lost connection without retry (max response errors exceeded)
            print("Device is not responding. Bye-bye")
            self._conn_state = ConnectionState.LOST

    def _cancel_request(self, req):
        print(f"Command {req.control_cmd.name} was canceled\n", end='')
        self._request_table.pop(req.request_id, None)
        self._cntrl_cmd_state = ControlCmdState.CANCELED

    def _cancel_all_requests(self):
        for req_id in list(self._request_table.keys()):
            # print(f"Command {req.control_cmd} was canceled\n", end='')
            self._request_table.pop(req_id)
        self._cntrl_cmd_state = ControlCmdState.CANCELED


    def establish_connection(self):
        self._clean_man_queue() # clean all tasks in manager queue
        self._cancel_all_requests() # clean all requests in reqest table
        self.handle_request(ControlCommands.HANDSHAKE)
        # blocking !
        try:
            task = self.man_queue.get(timeout = self._request_timeout + 0.5)
        except Empty:
            print("No response during establishing connection!\n", end='')
            self._cancel_all_requests() # clean all requests in reqest table
            return
        resp = self.handle_response(task)
        if (isinstance(resp, AcknowledgeResponse)  
            and resp.msg_code == MessageCode.ACK
            and resp.control_cmd_val == ControlCommands.HANDSHAKE.value):
           self._conn_state = ConnectionState.ESTABLISHED
        
    def set_reference_time(self):
        self._clean_man_queue() # clean all tasks in manager queue
        self._cancel_all_requests() # clean all requests in reqest table
        reference_time_us = time.time_ns() // 10**3 # int object in the end
        payload = reference_time_us.to_bytes(8, byteorder='little') # cast to uint64 in little-endian
        print(f"Time as payload part: {payload.hex(' ')}\n",end='')
        self.handle_request(ControlCommands.SET_REF_TIME, payload)
        # blocking !
        try:
            task = self.man_queue.get(timeout = self._request_timeout + 0.5)
        except Empty:
            print("No response during setting time!\n", end='')
            self._cancel_all_requests() # clean all requests in reqest table
            return
        
        resp = self.handle_response(task)
        if (isinstance(resp, AcknowledgeResponse)  
            and resp.msg_code == MessageCode.ACK
            and resp.control_cmd_val == ControlCommands.SET_REF_TIME.value):
            self.ref_time_us = reference_time_us

    def _clean_man_queue(self):
        while True:
            try:
                self.man_queue.get_nowait()
            except Empty:
                return

def main():
    stop_event = threading.Event()
    uart_transport = MsgCommunicator(port="/dev/ttyACM0")  # TODO: cfg for uart comm
    ManQueue = Queue() #TODO: change to PriorityQueue
    ManQueueTimeout = 0.05
    ScaledMeasQueue = Queue()

    request_table = {}
    request_timeout = 1 # req_wait_time > ack_timeout

    rx_thread = RxMsgHandlerThread(uart_transport, 
                                   ManQueue, 
                                   ScaledMeasQueue, 
                                   stop_event)

    app_manager_thread = ApplicationManager(uart_transport,
                                            ManQueue, 
                                            ManQueueTimeout,
                                            request_table,
                                            request_timeout,
                                            stop_event)
    try:
        rx_thread.start()
        app_manager_thread.start()
        app_manager_thread.join()
        print("App manager thread stopped\n",end='')
    except KeyboardInterrupt:
        print("Keyboard Interrupt. Closing application ... \n", end='')
    except serial.SerialException:
        print(f"({threading.current_thread().name}): Serial port error!")
    except TypeError as e:
        print(f"Error: {e}")
    except Exception as e:
        print(f"Unexpected error: {e}")
    finally:
        # set global event to finish other threads 
        stop_event.set()

        # stop keyboard thread
        app_manager_thread.stop_keyboard_listener()
        
        if app_manager_thread.is_alive():
            app_manager_thread.join(timeout=2.0)

        if rx_thread.is_alive():
            rx_thread.join(timeout=2.0) # wait for meas and log files to be closed 
        
        # close serial port 
        uart_transport.close_connection()
       


if __name__ == "__main__":
    main()
