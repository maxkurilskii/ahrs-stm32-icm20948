"""Вспомогательные объекты для unit-тестов ApplicationManager."""

import queue
import threading
import time

import serial

from .project_bindings import (
    AcknowledgeResponse,
    ApplicationManager,
    AppState,
    ConnectionState,
    ControlCmdState,
    ControlCommands,
    StatusResponse,
    MessageCode,
    PendingRequest,
)


class FakeTransport:
    """Минимальная заглушка MsgCommunicator."""

    def __init__(self):
        self.writes = []
        self.on_write = None
        self.fail_next_write = False

    def write_package(self, msg_code, payload):
        if self.fail_next_write:
            self.fail_next_write = False
            raise serial.SerialException("Fake UART write failure")

        record = (msg_code, bytes(payload))
        self.writes.append(record)

        # Позволяет тесту имитировать ответ MCU непосредственно при отправке.
        if self.on_write is not None:
            self.on_write(msg_code, bytes(payload))

    def read_package(self):
        raise NotImplementedError("FakeTransport не эмулирует UART RX")

    def close_connection(self):
        pass


class FakeKeyboardListener:
    """Заменяет реальный pynput.Listener: start() ничего не блокирует."""

    def __init__(self):
        self.start_calls = 0
        self.stop_calls = 0

    def start(self):
        self.start_calls += 1

    def stop(self):
        self.stop_calls += 1


class FakeClock:
    """Простой управляемый монотонный таймер для тестов таймаутов."""

    def __init__(self, initial=100.0):
        self.now = float(initial)

    def monotonic(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def make_manager(transport=None, request_timeout=0.1):
    """Создаёт ApplicationManager с изолированными очередями и состояниями."""
    transport = transport or FakeTransport()
    return ApplicationManager(
        transport=transport,
        man_queue=queue.Queue(),
        request_table={},
        request_timeout=request_timeout,
        stop_event=threading.Event(),
    )


def make_pending_request(request_id, command, timeout=1.0, now=None):
    """Создаёт PendingRequest по интерфейсу из текущей версии проекта."""
    if now is None:
        now = time.monotonic()
    return PendingRequest(
        request_id,
        command,
        deadline=now + timeout,
    )


def make_message(message_cls, **attrs):
    """Создаёт экземпляр сообщения, не завися от порядка аргументов __init__.

    Сначала пробует обычный конструктор dataclass/класса. Если сигнатура
    отличается, создаёт объект без __init__ и устанавливает нужные атрибуты.
    """
    try:
        return message_cls(**attrs)
    except TypeError:
        obj = object.__new__(message_cls)
        for name, value in attrs.items():
            object.__setattr__(obj, name, value)
        return obj


def make_ack(request_id, command, result=MessageCode.ACK):
    return make_message(
        AcknowledgeResponse,
        request_id=request_id,
        msg_code=result,
        error_code=0x00,
        control_cmd_val=command.value,
    )


def make_status_response(request_id, device_state):
    return make_message(
        StatusResponse,
        request_id=request_id,
        msg_code=MessageCode.DEVICE_STATUS,
        control_cmd_val=ControlCommands.CHECK_DEVICE_STATUS.value,
        error_code=0x00,
        dev_state_val=device_state.value,
    )


def set_established(manager):
    manager._conn_state = ConnectionState.ESTABLISHED
    manager._app_state = AppState.IDLE
    manager._cntrl_cmd_state = ControlCmdState.DONE
