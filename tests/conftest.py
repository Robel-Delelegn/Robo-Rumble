import pytest


@pytest.fixture(autouse=True)
def fresh_standard():
    """Tests may change limits, so never keep a standard that was worked out during another test."""
    from sumo import standard
    standard.current.cache_clear()
    yield
    standard.current.cache_clear()
