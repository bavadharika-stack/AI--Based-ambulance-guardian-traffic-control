"""Live state for the dashboard.

The control process (main.py) writes data/live_state.json a few times per
second; the Streamlit dashboard only READS it, so a dashboard refresh can never
touch the simulation.

Writes are atomic (temp file, then os.replace) so the dashboard never sees a
half-written file. On Windows os.replace fails while another program (a
reader, a virus scanner) has the file open. In the running loop that does not
matter - the next write follows 0.5 s later - but the final shutdown write has
no successor, so publish() can retry (see `retries`).

The dashboard must never trust "running" alone: if the control process is
killed, nothing writes running=false. is_live() therefore also requires a
recent update.
"""

import json
import logging
import os
import time
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

import config

logger = logging.getLogger(__name__)


class StatePublisher:
    def __init__(self, path=None, retry_delay_s=None, sleep=time.sleep):
        self.path = Path(config.STATE_FILE if path is None else path)
        self._retry_delay_s = (config.STATE_PUBLISH_RETRY_DELAY_S
                               if retry_delay_s is None else retry_delay_s)
        self._sleep = sleep
        self._warned = False

    def _write_once(self, state):
        """One atomic write attempt. Returns None on success, else the OSError."""
        tmp = self.path.with_name(self.path.name + ".tmp")
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_text(json.dumps(state, default=str), encoding="utf-8")
            os.replace(tmp, self.path)
            return None
        except OSError as exc:
            try:
                tmp.unlink()
            except OSError:
                pass
            return exc

    def publish(self, state, retries=0):
        """Write `state` (a dict) atomically. Returns True on success; never raises.

        With retries=N a failed write is attempted up to N more times, pausing
        retry_delay_s between attempts (used for the final shutdown write).
        """
        error = None
        for attempt in range(retries + 1):
            error = self._write_once(state)
            if error is None:
                self._warned = False
                return True
            if attempt < retries:
                self._sleep(self._retry_delay_s)
        if not self._warned:
            self._warned = True
            logger.warning("Could not publish %s: %s (will keep retrying quietly)",
                           self.path, error)
        return False


def write_road_map(points, path=None):
    """Save the road shape, a list of (x, y) points, for the dashboard map."""
    target = Path(config.ROAD_MAP_FILE if path is None else path)
    target.parent.mkdir(parents=True, exist_ok=True)
    unique = sorted({(round(x, 1), round(y, 1)) for x, y in points})
    target.write_text(json.dumps(unique), encoding="utf-8")


def read_state(path=None):
    """Return the latest published state dict, or None if missing / unreadable."""
    target = Path(config.STATE_FILE if path is None else path)
    try:
        return json.loads(target.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def state_age_s(state, now=None):
    """Seconds since the state was last written, or None if it cannot be determined."""
    try:
        written = datetime.fromisoformat(state["updated_at"])
    except (TypeError, KeyError, ValueError):
        return None
    return ((now or datetime.now()) - written).total_seconds()


def is_live(state, max_age_s=None, now=None):
    """True only if the state says running AND was updated recently."""
    limit = config.STATE_STALE_AFTER_S if max_age_s is None else max_age_s
    if not state or state.get("running") is not True:
        return False
    age = state_age_s(state, now)
    return age is not None and age <= limit


def build_state(*, now, wall_time, running, total, categories, speeds, density,
                signals, ambulances, emergency, alerts, errors, max_vehicles=None,
                positions=None, junctions=None, guardian=None,
                decisions=None, safety=None):
    """Assemble the dashboard state from the modules' snapshots (pure function).

    speeds: SpeedSnapshot   density: DensityResult   ambulances: [AmbulanceStatus]
    positions: {actor id: (x, y[, heading])}   junctions: {name: (x, y) of its centre}
    signals/emergency/alerts/errors: the plain dicts the modules already produce.
    """
    positions = positions or {}
    limit = config.STATE_MAX_VEHICLES if max_vehicles is None else max_vehicles
    vehicles = [{"actor_id": v.actor_id, "category": v.category, "type_id": v.type_id,
                 "speed_kmh": round(v.speed_kmh, 1), "state": v.state,
                 "long_stopped": v.long_stopped,
                 **dict(zip(("x", "y", "yaw"),
                            (tuple(positions.get(v.actor_id, ())) + (None,) * 3)[:3]))}
                for v in sorted(speeds.vehicles, key=lambda item: item.actor_id)[:limit]]
    return {
        "running": running,
        "updated_at": wall_time.isoformat(timespec="seconds"),
        "sim_time_s": round(now, 2),
        "traffic": {
            "vehicle_count": total,
            "categories": dict(categories),
            "average_speed_kmh": round(speeds.average_kmh, 2),
            "stopped_count": speeds.stopped_count,
            "slow_count": speeds.slow_count,
            "long_stopped_ids": list(speeds.long_stopped_ids),
            "density": density.level,
            "density_reason": density.reason,
        },
        "vehicles": vehicles,
        "signals": signals,
        "junctions": dict(junctions or {}),
        "guardian": guardian or {},
        "decisions": list(decisions or []),
        "safety": safety or {},
        "ambulances": [asdict(status) for status in ambulances],
        "emergency": emergency,
        "alerts": alerts,
        "errors": errors,
    }