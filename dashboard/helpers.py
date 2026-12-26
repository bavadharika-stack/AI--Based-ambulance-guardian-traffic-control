"""Pure helper functions for the Streamlit dashboard.

No Streamlit and no CARLA in here, so everything is unit-testable offline.
The dashboard only READS data/live_state.json and the CSV logs written by the
control process (main.py); it never talks to the simulator.
"""

import pandas as pd

from modules.state_publisher import is_live, state_age_s

LIVE, STALE, STOPPED, NO_DATA = "LIVE", "STALE", "STOPPED", "NO DATA"

# Unicode escapes keep this file pure ASCII whatever the editor's encoding.
LIGHT_ICON = {"Green": "\U0001F7E2", "Yellow": "\U0001F7E1", "Red": "\U0001F534"}
UNKNOWN_LIGHT_ICON = "\u26AA"
DENSITY_LEVELS = ["LOW", "MEDIUM", "HIGH"]

VEHICLE_COLUMNS = ["actor_id", "category", "type_id", "speed_kmh", "state", "long_stopped"]
ACCIDENT_COLUMNS = ["accident_id", "detected_at", "vehicle_1_type", "vehicle_2_type",
                    "x", "y", "intensity", "severity", "collision_events"]


# -- liveness ------------------------------------------------------------------
def liveness(state, now=None, max_age_s=None):
    """Return (status, message) describing whether the control process is alive."""
    if not state:
        return NO_DATA, ("No state file yet. Start the control process: "
                         "py -3.12 main.py")
    age = state_age_s(state, now)
    if is_live(state, max_age_s, now):
        return LIVE, f"Updated {age:.0f} s ago"
    if state.get("running") is False:
        return STOPPED, "The control process shut down cleanly. Showing its last state."
    shown = "an unknown time" if age is None else f"{age:.0f} s"
    return STALE, (f"No update for {shown}: the control process is not responding or "
                   "was killed. Showing its last state.")


# -- live state ------------------------------------------------------------------
def traffic_summary(state):
    traffic = state.get("traffic") or {}
    alerts = state.get("alerts") or {}
    return {
        "vehicle_count": traffic.get("vehicle_count", 0),
        "average_speed_kmh": float(traffic.get("average_speed_kmh") or 0.0),
        "density": traffic.get("density", "-"),
        "density_reason": traffic.get("density_reason", ""),
        "stopped_count": traffic.get("stopped_count", 0),
        "slow_count": traffic.get("slow_count", 0),
        "long_stopped_ids": list(traffic.get("long_stopped_ids") or []),
        "categories": dict(traffic.get("categories") or {}),
        "accident_count": alerts.get("accident_count", 0),
    }


def vehicles_frame(state):
    """Individual vehicle speeds, fastest first."""
    frame = pd.DataFrame(state.get("vehicles") or [], columns=VEHICLE_COLUMNS)
    return frame.sort_values("speed_kmh", ascending=False, ignore_index=True)


def lights_text(lights):
    """'<icon> id' for every light of an intersection, sorted by light id."""
    parts = [f"{LIGHT_ICON.get(lights[key], UNKNOWN_LIGHT_ICON)} {key}"
             for key in sorted(lights, key=lambda k: int(k))]
    return "  ".join(parts)


def signal_rows(state):
    rows = []
    for snap in state.get("signals") or []:
        rows.append({
            "Intersection": snap.get("intersection"),
            "Cycle state": snap.get("state") or "-",
            "Phase": snap.get("phase") or "-",
            "Seconds left": round(float(snap.get("seconds_left") or 0.0), 1) if snap.get("state") else 0.0,
            "Priority": snap.get("priority_phase") or "-",
            "Lights": (lights_text(snap.get("lights") or {}) if snap.get("state") else "released to CARLA"),
        })
    return rows


def ambulance_rows(state):
    rows = []
    for item in state.get("ambulances") or []:
        distance = item.get("distance_m")
        rows.append({
            "Ambulance id": item.get("actor_id"),
            "Nearest intersection": item.get("intersection") or "-",
            "Distance (m)": None if distance is None else round(float(distance), 1),
            "Trend": item.get("trend"),
            "In range": item.get("in_range"),
            "Position": f"({float(item.get('x') or 0.0):.1f}, {float(item.get('y') or 0.0):.1f})",
        })
    return rows


def priority_lines(state):
    emergency = state.get("emergency") or {}
    return [f"{grant['intersection']}: {grant['phase']} has priority"
            for grant in emergency.get("granted") or []]


# -- alerts and accidents -------------------------------------------------------------
def alert_rows(state, limit=15):
    """Recent alerts, newest first."""
    recent = (state.get("alerts") or {}).get("recent") or []
    rows = [{"Time": a.get("timestamp"), "Level": a.get("level"), "Type": a.get("kind"),
             "Message": a.get("message")} for a in recent]
    return list(reversed(rows))[:limit]


def latest_accident_info(state):
    """Display fields for the most recent accident, or None."""
    accident = (state.get("alerts") or {}).get("latest_accident")
    if not accident:
        return None

    def participant(kind, ident):
        return kind if ident is None else f"{kind} (id {ident})"

    return {
        "Accident id": accident.get("accident_id"),
        "Status": accident.get("status"),
        "Detected at": accident.get("detected_at"),
        "Vehicle 1": participant(accident.get("vehicle_1_type"), accident.get("vehicle_1_id")),
        "Vehicle 2": participant(accident.get("vehicle_2_type"), accident.get("vehicle_2_id")),
        "Location (x, y)": f"({accident.get('x', 0.0):.1f}, {accident.get('y', 0.0):.1f})",
        "Intensity": f"{accident.get('intensity', 0.0):.0f} ({accident.get('severity')})",
    }


def accident_table(frame, limit=10):
    """Accident log as a display table, newest first."""
    if frame.empty:
        return pd.DataFrame()
    columns = [c for c in ACCIDENT_COLUMNS if c in frame.columns]
    return frame[columns].iloc[::-1].head(limit).reset_index(drop=True)


# -- historical data (CSV logs) ------------------------------------------------------------
def read_csv_safe(path, tail=None):
    """Read a CSV log; a missing, empty, locked or half-written file gives an empty frame."""
    try:
        frame = pd.read_csv(path)
    except (OSError, ValueError):
        return pd.DataFrame()
    return frame.tail(tail) if tail else frame


def history_frame(traffic):
    """Vehicle count and average speed indexed by time, for line charts."""
    needed = {"timestamp", "vehicle_count", "avg_speed_kmh"}
    if traffic.empty or not needed <= set(traffic.columns):
        return pd.DataFrame()
    frame = traffic[["timestamp", "vehicle_count", "avg_speed_kmh"]].copy()
    frame["timestamp"] = pd.to_datetime(frame["timestamp"], errors="coerce")
    return frame.dropna(subset=["timestamp"]).set_index("timestamp")


def density_counts(traffic):
    """Number of samples spent in each density level (LOW / MEDIUM / HIGH)."""
    if traffic.empty or "density" not in traffic.columns:
        return pd.Series(0, index=DENSITY_LEVELS)
    return traffic["density"].value_counts().reindex(DENSITY_LEVELS, fill_value=0)


def history_stats(traffic):
    needed = {"vehicle_count", "avg_speed_kmh"}
    if traffic.empty or not needed <= set(traffic.columns):
        return {"samples": 0, "mean_speed_kmh": None, "peak_vehicles": None}
    return {"samples": len(traffic),
            "mean_speed_kmh": round(float(traffic["avg_speed_kmh"].mean()), 1),
            "peak_vehicles": int(traffic["vehicle_count"].max())}

# -- run separation for the history charts ----------------------------------------
# Samples come every 2 s (stalls of about 4 s were seen); restarting main.py takes
# about 10 s, so a longer pause than this means a new run.
RUN_GAP_S = 8.0


def latest_run_rows(traffic, gap_s=RUN_GAP_S):
    """Keep only the most recent run of a traffic-log frame.

    The CSV logs are appended to by every run, so one file can hold several runs
    hours apart; plotting them together draws misleading diagonal lines. A new
    run starts wherever two consecutive samples are more than gap_s seconds
    apart, or where the simulation time or the accident count goes backwards
    (both only ever grow within a run). Rows with an unreadable timestamp are dropped.
    """
    if traffic.empty or "timestamp" not in traffic.columns:
        return traffic
    times = pd.to_datetime(traffic["timestamp"], errors="coerce")
    valid = traffic[times.notna()]
    times = times[times.notna()]
    if valid.empty:
        return valid
    new_run = times.diff().dt.total_seconds() > gap_s
    for column in ("sim_time_s", "accident_count"):
        if column in valid.columns:
            new_run |= pd.to_numeric(valid[column], errors="coerce").diff() < 0
    breaks = new_run[new_run]
    if breaks.empty:
        return valid
    return valid.loc[breaks.index[-1]:]
