from omni_base.base_bridge import tick_difference


def test_tick_wraparound():
    assert tick_difference(105, 100) == 5
    assert tick_difference(-2**31 + 2, 2**31 - 3) == 5
    assert tick_difference(2**31 - 3, -2**31 + 2) == -5
