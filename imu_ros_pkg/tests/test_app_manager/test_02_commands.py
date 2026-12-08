"""Проверка допуска пользовательских команд и реакции на ACK/NACK."""

from unittest.mock import Mock

from .helpers import make_ack, make_pending_request, set_established
from .project_bindings import (
    AppState,
    ControlCmdState,
    ControlCommands,
    KeyBoardCommmands,
    MessageCode,
)


def test_start_measurement_is_allowed_from_idle(manager):
    set_established(manager)
    manager.handle_request = Mock()

    manager.handle_keyboard_command(KeyBoardCommmands.START_QUAT_MEAS)

    manager.handle_request.assert_called_once_with(ControlCommands.START_QUAT_MEAS)


def test_stop_measurement_is_allowed_only_while_stream_is_active(manager):
    set_established(manager)
    manager._app_state = AppState.IDLE
    manager.handle_request = Mock()

    manager.handle_keyboard_command(KeyBoardCommmands.STOP_QUAT_MEAS)
    manager.handle_request.assert_not_called()

    manager._app_state = AppState.QUAT_STREAM_ACTIVE
    manager.handle_keyboard_command(KeyBoardCommmands.STOP_QUAT_MEAS)
    manager.handle_request.assert_called_once_with(ControlCommands.STOP_QUAT_MEAS)


def test_new_user_command_is_ignored_while_another_request_is_pending(manager):
    set_established(manager)
    manager._cntrl_cmd_state = ControlCmdState.PENDING
    manager.handle_request = Mock()

    manager.handle_keyboard_command(KeyBoardCommmands.START_QUAT_MEAS)

    manager.handle_request.assert_not_called()


def test_user_commands_are_ignored_when_device_state_is_unknown(manager):
    set_established(manager)
    manager._app_state = AppState.UNKNOWN
    manager.handle_request = Mock()

    manager.handle_keyboard_command(KeyBoardCommmands.START_QUAT_MEAS)

    manager.handle_request.assert_not_called()


def test_shutdown_is_processed_even_while_request_is_pending(manager):
    set_established(manager)
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    manager.handle_keyboard_command(KeyBoardCommmands.SHUTDOWN)

    assert manager._stop_event.is_set()


def test_ack_completes_start_command_and_updates_device_state(manager):
    set_established(manager)
    request_id = 42
    command = ControlCommands.START_QUAT_MEAS
    manager._request_table[request_id] = make_pending_request(request_id, command)
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    response = make_ack(request_id, command, MessageCode.ACK)
    manager.handle_response(response)

    assert request_id not in manager._request_table
    assert manager._cntrl_cmd_state is ControlCmdState.DONE
    assert manager._app_state is AppState.QUAT_STREAM_ACTIVE


def test_nack_cancels_request_without_changing_device_state(manager):
    set_established(manager)
    manager._app_state = AppState.IDLE
    request_id = 43
    command = ControlCommands.START_QUAT_MEAS
    manager._request_table[request_id] = make_pending_request(request_id, command)
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    response = make_ack(request_id, command, MessageCode.NACK)
    result = manager.handle_response(response)

    assert result is not None
    assert request_id not in manager._request_table
    assert manager._cntrl_cmd_state is ControlCmdState.CANCELED
    assert manager._app_state is AppState.IDLE
