"""Module 10 - Data logging (CSV).

Writes the traffic data the project needs for graphs and reports:
  traffic_log.csv      one row per sample: counts, average speed, density, ...
  vehicle_speeds.csv   one row per vehicle per sample
  signal_log.csv       every traffic-signal phase change
  emergency_log.csv    ambulance detection and emergency-priority events
(The accident log is written by AccidentLog in accident_detection.py.)

Logging must never stop the traffic loop: if a file cannot be written (for
example it is open in Excel) a warning is logged once and writing is retried
on the next call.
"""

import csv
import logging
from datetime import datetime
from pathlib import Path

import config

logger = logging.getLogger(__name__)

CATEGORY_COLUMNS = {"car": "cars", "bus": "buses", "truck": "trucks",
                    "ambulance": "ambulances", "police": "police",
                    "two_wheeler": "two_wheelers"}

TRAFFIC_FIELDS = ["timestamp", "sim_time_s", "vehicle_count",
                  *CATEGORY_COLUMNS.values(),
                  "avg_speed_kmh", "stopped_count", "slow_count", "density",
                  "priority_active", "accident_count"]
SPEED_FIELDS = ["timestamp", "sim_time_s", "actor_id", "category", "type_id",
                "speed_kmh", "state"]
SIGNAL_FIELDS = ["timestamp", "sim_time_s", "intersection", "event", "phase",
                 "green_s", "priority", "queued"]
EMERGENCY_FIELDS = ["timestamp", "sim_time_s", "event", "intersection", "phase",
                    "actor_id", "distance_m", "reason", "x", "y"]


def _r(value, digits=2):
    return round(value, digits) if isinstance(value, float) else value


class CsvTable:
    """An append-only CSV file with a fixed set of columns (header written once)."""

    def __init__(self, path, fields):
        self.path = Path(path)
        self.fields = list(fields)

    def append_many(self, rows):
        rows = list(rows)
        if not rows:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        write_header = not self.path.exists() or self.path.stat().st_size == 0
        with self.path.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=self.fields,
                                    extrasaction="ignore", restval="")
            if write_header:
                writer.writeheader()
            writer.writerows(rows)

    def append(self, row):
        self.append_many([row])

    def read_all(self):
        if not self.path.exists():
            return []
        with self.path.open(newline="", encoding="utf-8") as handle:
            return list(csv.DictReader(handle))


class DataLogger:
    """Writes samples and events to the project's CSV files."""

    def __init__(self, directory=None, sample_interval_s=None, wall_clock=datetime.now):
        def target(configured):
            return configured if directory is None else Path(directory) / configured.name

        self.traffic = CsvTable(target(config.TRAFFIC_LOG_FILE), TRAFFIC_FIELDS)
        self.speeds = CsvTable(target(config.VEHICLE_SPEEDS_FILE), SPEED_FIELDS)
        self.signals = CsvTable(target(config.SIGNAL_LOG_FILE), SIGNAL_FIELDS)
        self.emergency = CsvTable(target(config.EMERGENCY_LOG_FILE), EMERGENCY_FIELDS)
        self._interval = (config.LOG_SAMPLE_INTERVAL_S
                          if sample_interval_s is None else sample_interval_s)
        self._wall_clock = wall_clock
        self._next_sample = None
        self._warned = set()

    # -- helpers ----------------------------------------------------------------
    def _stamp(self):
        return self._wall_clock().isoformat(timespec="seconds")

    def _write(self, table, rows):
        rows = list(rows)
        if not rows:
            return True
        try:
            table.append_many(rows)
        except OSError as exc:
            if table.path not in self._warned:
                self._warned.add(table.path)
                logger.warning("Could not write to %s: %s (will keep retrying quietly)",
                               table.path, exc)
            return False
        self._warned.discard(table.path)
        return True

    # -- periodic samples ----------------------------------------------------------
    def sample_due(self, now):
        return self._next_sample is None or now >= self._next_sample

    def log_sample(self, now, total, categories, speeds, density,
                   priority_active=0, accident_count=0):
        """Write one traffic row plus one row per vehicle.

        `categories` maps category -> count, `speeds` is a SpeedSnapshot and
        `density` a DensityResult. Returns True if the traffic row was saved.
        """
        self._next_sample = now + self._interval
        stamp = self._stamp()
        row = {"timestamp": stamp, "sim_time_s": _r(now), "vehicle_count": total,
               "avg_speed_kmh": _r(speeds.average_kmh),
               "stopped_count": speeds.stopped_count, "slow_count": speeds.slow_count,
               "density": density.level, "priority_active": priority_active,
               "accident_count": accident_count}
        for category, column in CATEGORY_COLUMNS.items():
            row[column] = categories.get(category, 0)
        saved = self._write(self.traffic, [row])
        self._write(self.speeds, [
            {"timestamp": stamp, "sim_time_s": _r(now), "actor_id": v.actor_id,
             "category": v.category, "type_id": v.type_id,
             "speed_kmh": _r(v.speed_kmh), "state": v.state}
            for v in speeds.vehicles])
        return saved

    # -- events ------------------------------------------------------------------------
    def log_signal_events(self, events):
        """Log traffic-signal events (GREEN, YELLOW, ALL_RED, ...); returns rows written."""
        stamp = self._stamp()
        rows = [{"timestamp": stamp, "sim_time_s": _r(e["time"]),
                 "intersection": e.get("intersection"), "event": e.get("event"),
                 "phase": e.get("phase"), "green_s": _r(e.get("green_s")),
                 "priority": e.get("priority"),
                 "queued": ";".join(str(q) for q in e["queued"]) if "queued" in e else ""}
                for e in events]
        return len(rows) if self._write(self.signals, rows) else 0

    def log_emergency_events(self, events):
        """Log ambulance detection and emergency-priority events; returns rows written."""
        stamp = self._stamp()
        rows = [{"timestamp": stamp, "sim_time_s": _r(e["time"]), "event": e.get("event"),
                 "intersection": e.get("intersection"),
                 "phase": e.get("target_phase") or e.get("released_phase") or e.get("phase"),
                 "actor_id": e.get("actor_id"), "distance_m": _r(e.get("distance_m")),
                 "reason": e.get("reason"), "x": _r(e.get("x")), "y": _r(e.get("y"))}
                for e in events]
        return len(rows) if self._write(self.emergency, rows) else 0