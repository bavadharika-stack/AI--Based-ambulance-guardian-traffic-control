"""Small shared helpers."""

import logging

import config


def setup_logging(level=None, log_file=None):
    """Configure console (and optional file) logging for the whole project."""
    level_name = (level or config.LOG_LEVEL).upper()
    handlers = [logging.StreamHandler()]
    if log_file:
        config.LOG_DIR.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(config.LOG_DIR / log_file, encoding="utf-8"))
    logging.basicConfig(
        level=getattr(logging, level_name, logging.INFO),
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
        handlers=handlers,
        force=True,
    )