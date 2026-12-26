"""Live monitoring dashboard (Streamlit).

Run:   py -3.12 -m streamlit run dashboard\\app.py

This page only READS data/live_state.json and the CSV logs written by the
control process (main.py). It never imports CARLA and never talks to the
simulator, so refreshing, restarting or closing the dashboard cannot affect the
simulation.
"""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import pandas as pd
import streamlit as st

import config
from dashboard import friendly, helpers
from modules.comparison import ACCIDENTS, compare, read_summaries
from modules.state_publisher import read_state

st.set_page_config(page_title="AI Traffic Management", layout="wide")
st.title("AI-Based Intelligent Traffic Management System")
st.caption("A computer program watches a simulated town, controls its traffic lights, "
           "clears the way for ambulances and reports accidents. This page shows what it sees.")

SIMPLE, TECHNICAL = "Simple", "Technical"
view = st.sidebar.radio("View", [SIMPLE, TECHNICAL], captions=[
    "Everyday language", "All figures, for engineers"])

auto_refresh = st.sidebar.checkbox("Auto-refresh", value=True)
refresh_s = st.sidebar.slider("Refresh every (seconds)", 1, 10, 3)
history_rows, latest_run_only = 600, True
if view == TECHNICAL:
    history_rows = st.sidebar.slider("History window (samples, one per 2 s)",
                                     30, 600, 300, step=30)
    latest_run_only = st.sidebar.checkbox("History: latest run only", value=True)
st.sidebar.caption("To start the traffic system, open a second PowerShell window in the "
                   "project folder and run:\n\n"
                   "py -3.12 main.py --vehicles 30 --ambulances 1")
run_every = refresh_s if auto_refresh else None


def show_status(status, message):
    if status == helpers.LIVE:
        st.success(f"LIVE - {message}")
    elif status == helpers.STOPPED:
        st.warning(f"STOPPED - {message}")
    elif status == helpers.STALE:
        st.error(f"NOT RESPONDING - {message}")
    else:
        st.info(f"NO DATA - {message}")


@st.cache_data(show_spinner=False, max_entries=8)
def load_csv(path, version):
    return helpers.read_csv_safe(path)


@st.cache_data(show_spinner=False, max_entries=2)
def load_roads(path, version):
    return friendly.road_path(friendly.read_roads(Path(path)))


def changed(path):
    """Changes whenever the file does, so an unchanged file is not read again."""
    try:
        info = Path(path).stat()
    except OSError:
        return None
    return info.st_mtime_ns, info.st_size


def traffic_history():
    log = load_csv(config.TRAFFIC_LOG_FILE, changed(config.TRAFFIC_LOG_FILE))
    if latest_run_only:
        log = helpers.latest_run_rows(log)
    return log.tail(history_rows)


def simple_view(state, status):
    accident_log = load_csv(config.ACCIDENT_LOG_FILE, changed(config.ACCIDENT_LOG_FILE))
    roads = load_roads(str(config.ROAD_MAP_FILE), changed(config.ROAD_MAP_FILE))
    summaries = read_summaries(config.RUN_SUMMARY_FILE)
    st.html(friendly.page_html(state, status, helpers.history_frame(traffic_history()),
                               accident_log, roads,
                               compare(summaries), compare(summaries, factor=ACCIDENTS)))


@st.fragment(run_every=run_every)
def live_view():
    state = read_state(config.STATE_FILE)
    status, message = helpers.liveness(state)
    if view == SIMPLE:
        simple_view(state, status)
    else:
        technical_view(state, status, message)


def technical_view(state, status, message):
    show_status(status, message)
    if not state:
        return
    st.caption(f"Last update {state.get('updated_at')} - simulation time "
               f"{state.get('sim_time_s')} s")
    summary = helpers.traffic_summary(state)

    # Every section gets its own fixed place. Accidents and warnings add lines to the
    # page; without this they would shift every element below them on each change.
    overview_box, signals_box, emergency_box, accidents_box, history_box = (
        st.container() for _ in range(5))

    # ---- traffic overview --------------------------------------------------------
    with overview_box:
        st.subheader("Traffic overview")
        c1, c2, c3, c4 = st.columns(4)
        c1.metric("Vehicles detected", summary["vehicle_count"])
        c2.metric("Average speed (km/h)", f"{summary['average_speed_kmh']:.1f}")
        c3.metric("Traffic density", summary["density"])
        c4.metric("Accidents (this run)", summary["accident_count"])
        st.caption(f"Density rule: {summary['density_reason']}")

        left, right = st.columns([1, 2])
        with left:
            st.caption("Vehicles by category")
            if summary["categories"]:
                st.bar_chart(pd.Series(summary["categories"]))
            st.write(f"Stopped: {summary['stopped_count']}  |  Slow: {summary['slow_count']}")
            if summary["long_stopped_ids"]:
                st.warning("Stopped for a long time (may be waiting at a red light): "
                           + ", ".join(str(i) for i in summary["long_stopped_ids"]))
        with right:
            st.caption("Individual vehicle speeds")
            st.dataframe(helpers.vehicles_frame(state), hide_index=True, height=300)

    # ---- traffic signals ------------------------------------------------------------
    with signals_box:
        st.subheader("Traffic signals")
        st.dataframe(pd.DataFrame(helpers.signal_rows(state)), hide_index=True)

    # ---- ambulances and emergency priority ----------------------------------------------
    with emergency_box:
        st.subheader("Ambulances and emergency priority")
        lines = helpers.priority_lines(state)
        if lines:
            st.warning("EMERGENCY PRIORITY ACTIVE\n\n" + "\n\n".join(lines))
        else:
            st.success("No emergency priority active")
        ambulances = helpers.ambulance_rows(state)
        if ambulances:
            st.dataframe(pd.DataFrame(ambulances), hide_index=True)
        else:
            st.info("No ambulance detected")

    # ---- accidents ----------------------------------------------------------------------------
    with accidents_box:
        st.subheader("Accidents")
        latest = helpers.latest_accident_info(state)
        if latest:
            st.error(f"LATEST ACCIDENT - {latest['Status']}")
            for label, value in latest.items():
                st.write(f"**{label}:** {value}")
        else:
            st.success("No accidents detected this run")
        alerts = helpers.alert_rows(state)
        if alerts:
            st.caption("Recent alerts (newest first)")
            st.dataframe(pd.DataFrame(alerts), hide_index=True)
        accident_log = load_csv(config.ACCIDENT_LOG_FILE, changed(config.ACCIDENT_LOG_FILE))
        st.caption(f"Accident log file (all runs): {len(accident_log)} records")
        table = helpers.accident_table(accident_log)
        if not table.empty:
            st.dataframe(table, hide_index=True)

    # ---- history ---------------------------------------------------------------------------------
    with history_box:
        st.subheader("Historical traffic statistics")
        traffic_log = traffic_history()
        history = helpers.history_frame(traffic_log)
        if history.empty:
            st.info("No history yet: the control process writes a sample every 2 s.")
        else:
            stats = helpers.history_stats(traffic_log)
            scope = "latest run" if latest_run_only else "all runs"
            st.caption(f"{stats['samples']} samples ({scope}) - mean speed "
                       f"{stats['mean_speed_kmh']} km/h - peak {stats['peak_vehicles']} vehicles")
            h1, h2, h3 = st.columns(3)
            h1.caption("Vehicles detected")
            h1.line_chart(history["vehicle_count"])
            h2.caption("Average speed (km/h)")
            h2.line_chart(history["avg_speed_kmh"])
            h3.caption("Samples per density level")
            h3.bar_chart(helpers.density_counts(traffic_log))

        errors = state.get("errors") or {}
        if errors.get("count"):
            st.caption(f"Control process stage errors: {errors['count']} (last: {errors.get('last')})")


live_view()