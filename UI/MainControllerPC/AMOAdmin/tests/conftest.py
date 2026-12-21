"""Qt runs without a display in tests."""

import os

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')


@pytest.fixture
def server():
    from fake_server import FakeServer

    fake = FakeServer()
    yield fake
    fake.stop()
