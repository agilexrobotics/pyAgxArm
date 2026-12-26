from unittest.mock import patch

import pytest

from pyAgxArm.utiles.fps import FPSManager


@pytest.mark.parametrize("elapsed", [0.125, 0.25])
def test_periodic_fps_uses_elapsed_time(elapsed):
    manager = FPSManager()
    manager.add_variable("frames")
    manager.set_cal_fps_time_interval(0.125)

    with patch("pyAgxArm.utiles.fps.time") as clock:
        clock.perf_counter.return_value = 10.0

        def wait_for_sample(interval):
            if clock.perf_counter.return_value == 10.0:
                for _ in range(4):
                    manager.increment("frames")
                clock.perf_counter.return_value += elapsed
            else:
                manager.stop_event.set()

        with patch.object(manager.stop_event, "wait", side_effect=wait_for_sample):
            manager._calculate_fps()

    assert manager.get_fps("frames") == 4 / elapsed
    manager.set_cal_fps_time_interval(0.5)
    assert manager.get_fps("frames") == 4 / elapsed
