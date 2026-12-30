import logging

import pytest

from pyAgxArm.utiles.logger_mag import LoggerManager


@pytest.fixture
def manager(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    (tmp_path / "logs").mkdir()
    monkeypatch.setattr(LoggerManager, "_instances", {})
    LoggerManager.init_logger("test-file-update", log_to_file=True, log_file_path="logs/current.log")
    try:
        yield LoggerManager
    finally:
        logger = LoggerManager.get_logger("test-file-update").logger
        for handler in list(logger.handlers):
            logger.removeHandler(handler)
            handler.close()


def update(manager, **kwargs):
    manager.update_logger("test-file-update", local_area="test", log_to_file=True, **kwargs)


def test_same_relative_path_does_not_truncate_the_log(manager, tmp_path):
    logger = manager.get_logger("test-file-update")
    logger.info("before")
    update(manager, force_update=True)
    logger.info("after")
    text = (tmp_path / "logs/current.log").read_text()
    assert "before" in text and "after" in text


def test_declined_change_does_not_replace_the_stored_path(manager):
    update(manager, log_file_path="other.log")
    assert manager.get_log_file_path("test-file-update") == "logs/current.log"


def test_forced_change_switches_to_new_directory_and_closes_old_file(manager, tmp_path):
    logger = manager.get_logger("test-file-update")
    old = next(h for h in logger.logger.handlers if isinstance(h, logging.FileHandler))
    update(manager, log_file_path="nested/next.log", force_update=True)
    assert old.stream is None
    logger.info("new destination")
    assert "new destination" in (tmp_path / "nested/next.log").read_text()


def test_failed_change_keeps_the_original_file_active(manager, tmp_path):
    (tmp_path / "occupied").write_text("file")
    with pytest.raises(OSError):
        update(manager, log_file_path="occupied/next.log", force_update=True)
    manager.get_logger("test-file-update").info("still recording")
    assert "still recording" in (tmp_path / "logs/current.log").read_text()
    assert manager.get_log_file_path("test-file-update") == "logs/current.log"
