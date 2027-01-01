import os

import pytest


@pytest.fixture(autouse=True)
def own_domains(monkeypatch):
    """Tests that run at the same time stay out of each other's ROS domains."""
    from engine import ros
    first = 36 + 8 * (int(os.environ.get("PYTEST_XDIST_WORKER", "gw0")[2:]) % 8)      # 20 to 35 stay free for matches
    monkeypatch.setattr(ros, "DOMAINS", range(first, first + 8, 2))


@pytest.fixture(autouse=True)
def fresh_standard():
    """Tests may change limits, so never keep a standard that was worked out during another test."""
    from engine import standard
    standard.current.cache_clear()
    yield
    standard.current.cache_clear()
