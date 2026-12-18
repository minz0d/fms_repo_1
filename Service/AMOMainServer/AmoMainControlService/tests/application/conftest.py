"""Every application test runs on the in-memory store and on PostgreSQL."""

import pytest
from fms_world import build_world


@pytest.fixture(params=['memory', 'postgres'])
def world(request):
    if request.param == 'memory':
        return build_world()
    return build_world(request.getfixturevalue('open_store')())
