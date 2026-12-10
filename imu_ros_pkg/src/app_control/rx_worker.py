import threading
import struct
from queue import Queue, Full

import serial

from src.communication.com_protocol_codes import MessageCode
from src.communication.serial_handler import MsgCommunicator
from src.communication.device_responses import (
    AcknowledgeResponse,
    StatusResponse,
    ImuScaledMeasResponse,
    QuaternionMeasResponse
)


class RxMsgHandlerThread(threading.Thread):

    def __init__(
            self,
            transport: MsgCommunicator,
            manager_queue: Queue,
            scaled_meas_queue: Queue,
            stop_event: threading.Event):

        super().__init__(name="RxMsgHandler", daemon=True)

        self.transport = transport
        self.man_queue = manager_queue
        self.scaled_meas_queue = scaled_meas_queue
        self._stop_event = stop_event

    def run(self):

        parser = self.transport.msg_parser
        serial_port = self.transport._serial

        while not self._stop_event.is_set():

            try:
                # Check if the parser already has a complete frame.
                if parser.is_msg_available():
                    msg = parser.get_message()

                else:
                    # Read one byte first. This also lets us check stop_event
                    # regularly when no data is coming from UART.
                    data = serial_port.read(1)

                    if self._stop_event.is_set():
                        break

                    if not data:
                        continue

                    parser.process_bytes(data)

                    if parser.is_msg_available():
                        msg = parser.get_message()

                    else:
                        # Process the rest of the bytes currently in UART buffer.
                        bytes_waiting = serial_port.in_waiting

                        if bytes_waiting:
                            data = serial_port.read(bytes_waiting)
                            if data:
                                parser.process_bytes(data)

                        if not parser.is_msg_available():
                            continue

                        msg = parser.get_message()

                if self._stop_event.is_set():
                    break

                print(f"Received responce msg: {msg.hex(' ')}\n", end='')
                self.dispatch_received_message(msg)

            except serial.SerialException as e:
                print(f"({self.name}): UART read error: {e}\n", end='')
                print(f"({self.name}): Stopping application ...\n", end='')

                self._stop_event.set()
                break

            except Full:
                print(
                    f"{self.name}: Message queue is full. Message dropped.\n",
                    end=''
                )

            except (ValueError, struct.error, IndexError) as e:
                print(f"{self.name}: Invalid incoming frame: {e}\n", end='')

        print(f"{self.name}: RX thread stopped.\n", end='')

    def dispatch_received_message(self, msg: bytes):

        # Frame: start byte + message code + payload length + payload + CRC.
        if len(msg) < 6:
            raise ValueError(f"Frame is too short: {len(msg)} bytes")

        msg_code = MessageCode(msg[1])
        payload = msg[3:-2]

        # ACK / NACK responses
        if msg_code in (MessageCode.ACK, MessageCode.NACK):

            if len(payload) < 4:
                raise ValueError(
                    f"Invalid ACK/NACK payload length: {len(payload)}"
                )

            self.man_queue.put_nowait(
                AcknowledgeResponse(
                    msg_code,
                    request_id=int.from_bytes(payload[:2], 'little'),
                    control_cmd_val=payload[2],
                    error_code_val=payload[3]
                )
            )

        # Device status response
        elif msg_code == MessageCode.DEVICE_STATUS:

            if len(payload) < 4:
                raise ValueError(
                    f"Invalid DEVICE_STATUS payload length: {len(payload)}"
                )

            self.man_queue.put_nowait(
                StatusResponse(
                    msg_code,
                    request_id=int.from_bytes(payload[:2], 'little'),
                    control_cmd_val=payload[2],
                    dev_state_val=payload[3]
                )
            )

            # Additional device parameters can be decoded here later.

        # Quaternion measurements
        elif msg_code == MessageCode.QUAT_MEAS:

            w, x, y, z, timestamp, _ = struct.unpack_from(
                '<4f1Q1H', payload, offset=0
            )

            # TODO: pass quaternion data to the logger.
            # self.quat_meas_logger.save_quaternions(
            #     QuaternionMeasResponse(w, x, y, z, timestamp)
            # )

        # Scaled IMU measurements
        elif msg_code == MessageCode.IMU_SCALED_MEAS:

            (
                a_x, a_y, a_z,
                g_x, g_y, g_z,
                m_x, m_y, m_z,
                timestamp, _
            ) = struct.unpack_from('<9f1Q1H', payload, offset=0)

            self.scaled_meas_queue.put_nowait(
                ImuScaledMeasResponse(
                    (a_x, a_y, a_z),
                    (g_x, g_y, g_z),
                    (m_x, m_y, m_z),
                    timestamp
                )
            )