import pytest

from .helpers import FakeKeyboardListener, FakeTransport, make_manager


@pytest.fixture
def transport():
    return FakeTransport()


@pytest.fixture
def manager(transport):
    instance = make_manager(transport=transport)
    # Не запускаем реальный pynput listener в unit-тестах.
    instance._kb_thread = FakeKeyboardListener()
    return instance
