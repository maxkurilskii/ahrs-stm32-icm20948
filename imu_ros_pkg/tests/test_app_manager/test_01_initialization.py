"""Инициализация: HANDSHAKE -> SET_REF_TIME -> KeyboardListener."""

from unittest.mock import Mock

from .project_bindings import ConnectionState


def test_initialization_order_and_listener_starts_last(manager, monkeypatch):
    events = []

    def fake_handshake():
        events.append("handshake")
        manager._conn_state = ConnectionState.ESTABLISHED

    def fake_set_reference_time():
        events.append("set_reference_time")
        manager.ref_time_us = 123456789

    monkeypatch.setattr(manager, "establish_connection", fake_handshake)
    monkeypatch.setattr(manager, "set_reference_time", fake_set_reference_time)

    manager._init_procedure()

    assert events == ["handshake", "set_reference_time"]
    assert manager._kb_thread.start_calls == 1
    assert manager.ref_time_us == 123456789


def test_handshake_is_retried_and_initialization_continues_on_success(manager, monkeypatch):
    attempts = {"count": 0}

    def fake_handshake():
        attempts["count"] += 1
        if attempts["count"] == 2:
            manager._conn_state = ConnectionState.ESTABLISHED

    def fake_set_reference_time():
        manager.ref_time_us = 987654321

    monkeypatch.setattr(manager, "establish_connection", fake_handshake)
    monkeypatch.setattr(manager, "set_reference_time", fake_set_reference_time)

    manager._init_procedure()

    assert attempts["count"] == 2
    assert manager._kb_thread.start_calls == 1


def test_handshake_failure_does_not_start_user_interface(manager, monkeypatch):
    attempts = {"count": 0}
    set_time = Mock()

    def fake_handshake():
        attempts["count"] += 1
        # Соединение намеренно не устанавливается.

    monkeypatch.setattr(manager, "establish_connection", fake_handshake)
    monkeypatch.setattr(manager, "set_reference_time", set_time)

    manager._init_procedure()

    assert attempts["count"] > 0
    set_time.assert_not_called()
    assert manager._kb_thread.start_calls == 0
    assert manager._conn_state is not ConnectionState.ESTABLISHED


def test_reference_time_failure_does_not_start_user_interface(manager, monkeypatch):
    def fake_handshake():
        manager._conn_state = ConnectionState.ESTABLISHED

    set_time = Mock()  # Не устанавливает manager.ref_time_us.

    monkeypatch.setattr(manager, "establish_connection", fake_handshake)
    monkeypatch.setattr(manager, "set_reference_time", set_time)

    manager._init_procedure()

    assert set_time.call_count > 0
    assert manager._kb_thread.start_calls == 0
    assert manager.ref_time_us is None
    assert manager._conn_state is not ConnectionState.ESTABLISHED
