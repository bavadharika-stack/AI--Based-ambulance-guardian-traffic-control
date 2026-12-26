"""Module 8 - Emergency alert system.

Turns accident events (from AccidentTracker) and emergency-priority events into
alerts:
  * prints a clear warning banner for every new accident,
  * keeps the latest accident and the most recent alerts in memory so the
    dashboard can display them (see snapshot()),
  * appends every alert to a JSON-lines log file.

Nothing in here may stop the traffic-management loop: printing and file
errors are caught and logged, never raised.
"""

import json
import logging
from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

import config
from modules.accident_detection import DETECTED, FINALIZED

logger = logging.getLogger(__name__)

CRITICAL, WARNING, INFO = "CRITICAL", "WARNING", "INFO"


@dataclass(frozen=True)
class Alert:
    alert_id: str
    timestamp: str
    kind: str
    level: str
    message: str
    details: dict


def _participant(type_id, actor_id):
    """'vehicle.audi.tt (id 90)', or just the type for objects without an id."""
    if actor_id is None:
        return type_id
    return f"{type_id} (id {actor_id})"


def format_accident_message(record):
    return (f"ACCIDENT {record.accident_id}: "
            f"{_participant(record.vehicle_1_type, record.vehicle_1_id)} and "
            f"{_participant(record.vehicle_2_type, record.vehicle_2_id)} "
            f"at ({record.x:.1f}, {record.y:.1f}), "
            f"intensity {record.intensity:.0f} [{record.severity}]")


class AlertSystem:
    """Creates, prints, stores and exposes alerts. Never raises."""

    def __init__(self, log_path=None, max_recent=None, printer=print,
                 wall_clock=datetime.now):
        self._path = Path(config.ALERT_LOG_FILE if log_path is None else log_path)
        self._recent = deque(maxlen=config.ALERT_RECENT_MAX
                             if max_recent is None else max_recent)
        self._printer = printer
        self._wall_clock = wall_clock
        self._counter = 0
        self.accident_count = 0
        self.latest_accident = None          # dict of the newest accident, for the dashboard

    # -- generic alert --------------------------------------------------------
    def raise_alert(self, kind, level, message, details=None, banner=False):
        wall = self._wall_clock()
        self._counter += 1
        alert = Alert(alert_id=f"ALERT-{wall:%Y%m%d-%H%M%S}-{self._counter:04d}",
                      timestamp=wall.isoformat(timespec="seconds"),
                      kind=kind, level=level, message=message,
                      details=dict(details or {}))
        self._recent.append(alert)
        self._save(alert)
        if banner:
            self._print_banner(alert)
        logger.debug("alert raised: %s %s", kind, message)
        return alert

    def _save(self, alert):
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            with self._path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(asdict(alert), default=str) + "\n")
        except OSError as exc:
            logger.warning("Could not write alert log %s: %s", self._path, exc)

    def _print_banner(self, alert):
        line = "!" * 76
        try:
            self._printer(f"\n{line}\n"
                          f"!!! {alert.level} ALERT [{alert.kind}]  {alert.timestamp}\n"
                          f"!!! {alert.message}\n{line}")
        except Exception as exc:             # a broken console must not stop the loop
            logger.warning("Could not print alert banner: %s", exc)

    # -- accidents -------------------------------------------------------------
    def handle_accident_event(self, event):
        """Handle one event from AccidentTracker.update(); returns the Alert or None."""
        kind = event.get("event")
        record = event.get("record")
        if record is None or kind not in (DETECTED, FINALIZED):
            return None
        data = asdict(record)

        if kind == DETECTED:
            self.accident_count += 1
            self.latest_accident = dict(data, status="DETECTED")
            return self.raise_alert("ACCIDENT", CRITICAL, format_accident_message(record),
                                    data, banner=True)

        # FINALIZED: update the stored accident only if it is the one on display
        if (self.latest_accident is None
                or self.latest_accident["accident_id"] == record.accident_id):
            self.latest_accident = dict(data, status="RECORDED")
        return self.raise_alert("ACCIDENT_RECORDED", INFO,
                                "Accident record saved: " + format_accident_message(record),
                                data)

    def handle_accident_events(self, events):
        alerts = [self.handle_accident_event(event) for event in events]
        return [alert for alert in alerts if alert is not None]

    # -- emergency vehicles ------------------------------------------------------
    def handle_emergency_event(self, event):
        """Alert on ambulance-priority activation and release; other events are ignored."""
        kind = event.get("event")
        if kind == "EMERGENCY_PRIORITY_ACTIVATED":
            message = (f"Emergency priority ACTIVATED at {event.get('intersection')}: "
                       f"{event.get('phase')} gets green for ambulance {event.get('actor_id')}")
            return self.raise_alert("EMERGENCY_PRIORITY", WARNING, message, event)
        if kind == "EMERGENCY_PRIORITY_RELEASED":
            message = (f"Emergency priority RELEASED at {event.get('intersection')} "
                       f"({event.get('phase')}): {event.get('reason')}")
            return self.raise_alert("EMERGENCY_PRIORITY", INFO, message, event)
        return None

    # -- dashboard ------------------------------------------------------------------
    def snapshot(self):
        return {"accident_count": self.accident_count,
                "latest_accident": dict(self.latest_accident) if self.latest_accident else None,
                "recent": [asdict(alert) for alert in self._recent]}