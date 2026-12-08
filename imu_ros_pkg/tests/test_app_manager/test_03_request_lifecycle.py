"""Регистрация запросов, request_id, ошибки TX и таймауты."""

import pytest
import serial

from .helpers import make_pending_request, set_established
from .project_bindings import AppState, ControlCmdState, ControlCommands


def test_request_is_registered_before_uart_write(manager, transport):
    set_established(manager)
    observed = {}

    def inspect_registration(msg_code, payload):
        request_id = int.from_bytes(payload[:2], "little")
        observed["request_id"] = request_id
        observed["registered_during_write"] = request_id in manager._request_table

    transport.on_write = inspect_registration

    manager.handle_request(ControlCommands.START_QUAT_MEAS)

    assert len(transport.writes) == 1
    assert observed["registered_during_write"] is True
    assert observed["request_id"] != 0
    assert observed["request_id"] in manager._request_table
    assert manager._cntrl_cmd_state is ControlCmdState.PENDING


def test_request_id_wraparound_skips_zero(manager):
    set_established(manager)
    manager._request_id = 0xFFFF

    manager.handle_request(ControlCommands.START_QUAT_MEAS)

    assert 1 in manager._request_table
    assert manager._request_id == 1


def test_uart_write_error_removes_pending_request_and_cancels_command(manager, transport):
    set_established(manager)
    transport.fail_next_write = True

    with pytest.raises(serial.SerialException):
        manager.handle_request(ControlCommands.START_QUAT_MEAS)

    assert manager._request_table == {}
    assert manager._cntrl_cmd_state is ControlCmdState.CANCELED


def test_expired_request_is_removed_and_device_state_becomes_unknown(manager):
    set_established(manager)
    request_id = 55
    command = ControlCommands.START_QUAT_MEAS
    manager._request_table[request_id] = make_pending_request(
        request_id, command, timeout=-1.0
    )
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    manager.check_pending_requests()

    assert request_id not in manager._request_table
    assert manager._app_state is AppState.UNKNOWN
    assert manager._cntrl_cmd_state is ControlCmdState.CANCELED


def test_response_with_unknown_request_id_does_not_complete_other_request(manager):
    set_established(manager)
    valid_id = 56
    command = ControlCommands.START_QUAT_MEAS
    manager._request_table[valid_id] = make_pending_request(valid_id, command)
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    # ACK с другим ID не должен завершить запрос valid_id.
    from .helpers import make_ack
    from .project_bindings import MessageCode

    manager.handle_response(make_ack(valid_id + 1, command, MessageCode.ACK))

    assert valid_id in manager._request_table
    # assert manager._app_state is AppState.UNKNOWN


def test_status_response_code_cannot_complete_start_command(manager):
    import pytest

    from .helpers import make_ack
    from .project_bindings import MessageCode

    set_established(manager)
    request_id = 57
    command = ControlCommands.START_QUAT_MEAS
    manager._request_table[request_id] = make_pending_request(request_id, command)
    manager._cntrl_cmd_state = ControlCmdState.PENDING

    wrong_response = make_ack(
        request_id, command, MessageCode.DEVICE_STATUS
    )
    manager.handle_response(wrong_response)

    assert request_id in manager._request_table
    # assert manager._app_state is AppState.UNKNOWN
