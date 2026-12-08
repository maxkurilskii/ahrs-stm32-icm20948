"""Восстановление состояния, потеря соединения и остановка приложения."""

import pytest
from unittest.mock import Mock

from .helpers import make_pending_request, make_status_response, set_established
from .project_bindings import (
    AppState,
    ConnectionState,
    ControlCmdState,
    ControlCommands,
)


def test_status_response_restores_actual_device_state(manager):
    set_established(manager)
    manager._app_state = AppState.UNKNOWN
    manager._app_unknown_counter = 1
    request_id = 70
    command = ControlCommands.CHECK_DEVICE_STATUS
    manager._request_table[request_id] = make_pending_request(request_id, command)
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    response = make_status_response(request_id, AppState.QUAT_STREAM_ACTIVE)
    manager.handle_response(response)

    assert manager._app_state is AppState.QUAT_STREAM_ACTIVE
    assert manager._app_unknown_counter == 0
    assert request_id not in manager._request_table
    assert manager._cntrl_cmd_state is ControlCmdState.DONE


def test_repeated_failed_status_checks_mark_connection_lost(manager, monkeypatch):
    set_established(manager)
    manager._app_state = AppState.UNKNOWN
    manager._app_unknown_counter = 0
    manager._app_unknown_limit = 2
    manager.handle_request = Mock()

    manager.check_device_status()
    manager.check_device_status()
    manager.check_device_status()

    assert manager._conn_state is ConnectionState.LOST
    # При лимите 2 должны отправиться только две реальные проверки состояния.
    assert manager.handle_request.call_count == 2



def test_unrecognized_device_state_does_not_crash_manager(manager):
    set_established(manager)
    manager._app_state = AppState.UNKNOWN
    request_id = 71
    command = ControlCommands.CHECK_DEVICE_STATUS
    manager._request_table[request_id] = make_pending_request(request_id, command)
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    response = make_status_response(request_id, AppState.IDLE)
    object.__setattr__(response, "dev_state_val", 0xFFFF)

    # Некорректное значение состояния должно быть обработано безопасно.
    manager.handle_response(response)

    assert manager._app_state is AppState.UNKNOWN


def test_shutdown_event_can_be_set_from_unknown_state(manager):
    manager._app_state = AppState.UNKNOWN

    # Команда SHUTDOWN должна обрабатываться до проверки AppState.
    from .project_bindings import KeyBoardCommmands

    manager.handle_keyboard_command(KeyBoardCommmands.SHUTDOWN)

    assert manager._stop_event.is_set()
