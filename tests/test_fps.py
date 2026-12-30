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


def test_short_window_does_not_discard_frames_for_longer_queries():
    manager = FPSManager(start_realtime_fps=True)
    manager.add_variable("frames")
    with patch("pyAgxArm.utiles.fps.time") as clock:
        for stamp in (9.0, 9.25, 9.875, 10.0):
            clock.perf_counter.return_value = stamp
            manager.increment("frames")

        assert manager.get_real_time_fps("frames", 1.0) == 4.0
        assert manager.get_real_time_fps("frames", 0.125) == 16.0
        assert manager.get_real_time_fps("frames", 1.0) == 4.0

        clock.perf_counter.return_value = 11.5
        assert manager.get_real_time_fps("frames", 1.0) == 0.0
        assert manager.get_real_time_fps("frames", 4.0) == 1.0


def test_realtime_queries_respect_the_history_limit_and_disabled_mode():
    manager = FPSManager(start_realtime_fps=True)
    manager.add_variable("frames", window_size=2)
    with patch("pyAgxArm.utiles.fps.time") as clock:
        clock.perf_counter.return_value = 42.0
        for _ in range(5):
            manager.increment("frames")
        assert manager.get_real_time_fps("frames") == 2.0
        assert manager.get_real_time_fps("missing") == 0.0
    assert FPSManager().get_real_time_fps("frames") == -1
