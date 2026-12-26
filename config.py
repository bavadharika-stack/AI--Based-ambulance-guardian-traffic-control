"""Central configuration for the AI Traffic Management project.

Every tunable value lives here so nothing is hardcoded across modules.
New sections (density thresholds, signal timings, ...) are added phase by phase.
"""

from pathlib import Path

# --- Paths ---------------------------------------------------------
BASE_DIR = Path(__file__).resolve().parent
DATA_DIR = BASE_DIR / "data"
LOG_DIR = BASE_DIR / "logs"

# --- CARLA connection ----------------------------------------------
CARLA_HOST = "127.0.0.1"
CARLA_PORT = 2000
CARLA_TIMEOUT_S = 10.0       # seconds to wait for the simulator
EXPECTED_MAP = "Town10HD_Opt"

# --- Logging ---------------------------------------------------------
LOG_LEVEL = "INFO"           # DEBUG, INFO, WARNING, ERROR

# --- Vehicle detection (Phase 2) ------------------------------------
VEHICLE_FILTER = "vehicle.*"

# Monitored traffic area in map coordinates (metres).
# None = monitor the whole map. Example of a restricted area:
#   {"x_min": -150.0, "x_max": 150.0, "y_min": -100.0, "y_max": 100.0}
MONITOR_AREA = None

# Classification rules, checked in order. A vehicle gets the category of the
# first rule whose keyword appears in its blueprint id (e.g. "vehicle.ford.ambulance").
# If nothing matches: 2 wheels -> "two_wheeler", otherwise "car".
VEHICLE_CLASS_RULES = [
    ("ambulance", ("ambulance",)),
    ("police", ("police",)),
    ("bus", ("volkswagen.t2", "fusorosa", "bus")),
    ("truck", ("firetruck", "carlacola", "cybertruck", "truck")),
]

# --- Speed monitoring (Phase 3) -------------------------------------
STOPPED_SPEED_KMH = 1.0          # below this a vehicle counts as STOPPED
SLOW_SPEED_KMH = 10.0            # below this (and not stopped) it counts as SLOW
LONG_STOPPED_AFTER_S = 30.0      # stopped for this long -> flagged long_stopped

# --- Traffic density (Phase 3) --------------------------------------
# Level from vehicle count, optionally raised by low average speed.
# Speed is only considered when at least min_vehicles_for_speed vehicles are present.
DENSITY_THRESHOLDS = {
    "medium_count": 6,            # count >= this -> at least MEDIUM
    "high_count": 15,             # count >= this -> HIGH
    "medium_speed_kmh": 25.0,     # avg speed <= this -> at least MEDIUM
    "high_speed_kmh": 10.0,       # avg speed <= this -> HIGH
    "min_vehicles_for_speed": 5,
}

# The limits above suit ONE area or intersection. The live system classifies the
# WHOLE map, where 15 vehicles are not dense, so it uses these limits instead.
MAP_DENSITY_THRESHOLDS = {
    "medium_count": 15,
    "high_count": 40,
    "medium_speed_kmh": 25.0,
    "high_speed_kmh": 15.0,
    "min_vehicles_for_speed": 5,
}

# --- Traffic signals (Phase 4) --------------------------------------
# "axis":     opposing approaches share a green (2 phases per intersection)
# "approach": one approach at a time (most conservative, like CARLA's default)
SIGNAL_PHASE_MODE = "axis"
SIGNAL_YELLOW_S = 3.0                   # yellow duration
SIGNAL_ALL_RED_S = 2.0                  # all-red clearance between phases
SIGNAL_MIN_GREEN_S = 8.0                # green with an empty approach
SIGNAL_MAX_GREEN_S = 25.0               # green is never longer than this
SIGNAL_SECONDS_PER_QUEUED_VEHICLE = 2.0 # extra green per queued vehicle

# Which vehicles count as "queued" for a phase: behind its stop line,
# within this distance along the lane, and within this sideways distance.
SIGNAL_QUEUE_RADIUS_M = 40.0
SIGNAL_QUEUE_LATERAL_TOL_M = 6.0
SIGNAL_QUEUE_LINE_SLACK_M = 2.0         # vehicles slightly past the line still count
# --- Ambulance detection (Phase 5) ----------------------------------
AMBULANCE_CATEGORY = "ambulance"        # vehicle category treated as an ambulance
AMBULANCE_DETECTION_RADIUS_M = 120.0    # intersections farther away are not "relevant"
AMBULANCE_TREND_WINDOW_S = 1.5          # approach/away is judged over this time span
AMBULANCE_MIN_RATE_MPS = 0.5            # distance changing slower than this = STATIONARY

# --- Emergency priority (Phase 6) -----------------------------------
SIGNAL_PRIORITY_HOLD_S = 4.0            # priority green is renewed in blocks of this length
SIGNAL_PRIORITY_MIN_GREEN_S = 3.0       # a running green is never cut for priority before this
SIGNAL_PRIORITY_CLEAR_S = 3.0           # after release, a held green continues this long
EMERGENCY_ACTIVATION_DISTANCE_M = 80.0  # ambulance this close (along its lane) triggers priority
# A queue in front of the ambulance needs time to drive away, so the green is asked
# for earlier the longer the queue is (never later than the distance above).
EMERGENCY_MAX_ACTIVATION_DISTANCE_M = 115.0
EMERGENCY_APPROACH_SPEED_MPS = 8.0      # typical ambulance speed in town
EMERGENCY_START_UP_S = 2.0              # drivers need this long to react to a green
GUARDIAN_LOOK_AHEAD_M = 50.0            # how far ahead of the ambulance obstacles are looked for
GUARDIAN_LANE_HALF_WIDTH_M = 2.2
WARM_UP_S = 20.0                        # a CARLA younger than this gets time to finish loading
START_CHECK_AFTER_S = 15.0              # by now at least one vehicle must have driven off
START_CHECK_MIN_KMH = 5.0
RUN_SUMMARY_FILE = DATA_DIR / "run_summary.csv"   # one row per finished run
DECISIONS_KEPT = 12                     # explained traffic light decisions on the dashboard
EMERGENCY_RELEASE_DISTANCE_M = 20.0     # moving away and this far from the centre = cleared
EMERGENCY_MAX_HOLD_S = 60.0             # safety limit for one claim
EMERGENCY_LOCKOUT_S = 30.0              # after a timeout the same ambulance cannot re-claim for this long

# --- Accident detection (Phase 7) -----------------------------------
COLLISION_SENSOR_BLUEPRINT = "sensor.other.collision"
COLLISION_MIN_INTENSITY = 100.0         # impulse magnitude (N*s) below which a contact is ignored
ACCIDENT_MERGE_WINDOW_S = 3.0           # contacts of one pair within this time are ONE accident
ACCIDENT_MAX_OPEN_S = 10.0              # contact still going on after this long -> save the record now
ACCIDENT_SEVERITY = {"moderate": 3000.0, "severe": 10000.0}   # placeholders: tune from real data
# Driving over a kerb gives a big impulse although nothing serious happened, so
# contacts with these surfaces are never rated higher than MINOR.
ACCIDENT_SURFACE_TYPES = ("static.sidewalk", "static.road", "static.roadline",
                          "static.ground", "static.terrain")
TOW_AFTER_S = 45.0                      # a crashed vehicle immobile this long is towed away
TOW_URGENT_AFTER_S = 15.0               # ... or only this long while an ambulance is held up nearby
TOW_URGENT_RADIUS_M = 80.0              # "nearby": ambulance this close to the crashed vehicle
JUNCTION_BLOCKED_AFTER_S = 30.0         # standing still INSIDE a junction this long = gridlock
JUNCTION_CLEAR_PAUSE_S = 10.0           # wait this long to see if traffic flows again
JUNCTION_BOX_MARGIN_M = 1.0             # the junction is the box around its stop lines
TOW_FORGET_AFTER_S = 10.0               # a crashed vehicle driving normally this long is fine again
TOW_DETACH_S = 1.0                      # pause between switching off its autopilot and removing it
TOW_EXEMPT_CATEGORIES = ("ambulance",)
ACCIDENT_LOG_FILE = DATA_DIR / "accident_log.csv"

# --- Accident prediction and prevention -----------------------------
RISK_RANGE_M = 45.0                     # vehicles farther apart are not compared
RISK_BRAKING_MPS2 = 2.5                 # rear-end: warn when it needs harder braking than this
RISK_MIN_CLOSING_MPS = 3.5              # rolling up slowly in a queue is normal
RISK_CROSSING_S = 2.5                   # crossing paths: warn when they meet within this time
NEAR_MISS_BRAKING_MPS2 = 5.0            # emergency braking needed = counted as a near miss
NEAR_MISS_S = 1.0                       # crossing paths: less than this until contact
WARNING_SLOWDOWN_PCT = 50.0             # a warned vehicle drives this much below the limit
WARNING_HOLD_S = 1.5                    # and gets its normal speed back this long after the risk
FORESEEN_WITHIN_S = 6.0                 # a crash counts as foreseen if warned this shortly before
DANGER_SPOT_RADIUS_M = 15.0             # accidents this close together are one danger spot
DANGER_SPOT_MIN_ACCIDENTS = 3

# --- Alerts and data logging (Phase 8) ------------------------------
ALERT_LOG_FILE = DATA_DIR / "alert_log.jsonl"
ALERT_RECENT_MAX = 50                   # alerts kept in memory for the dashboard
TRAFFIC_LOG_FILE = DATA_DIR / "traffic_log.csv"
VEHICLE_SPEEDS_FILE = DATA_DIR / "vehicle_speeds.csv"
SIGNAL_LOG_FILE = DATA_DIR / "signal_log.csv"
EMERGENCY_LOG_FILE = DATA_DIR / "emergency_log.csv"
LOG_SAMPLE_INTERVAL_S = 2.0             # seconds between traffic log samples

# --- Integration (Phase 8) ------------------------------------------
STATE_FILE = DATA_DIR / "live_state.json"   # read by the dashboard
DETECT_INTERVAL_S = 0.25                # vehicle detection / emergency check cadence
STATE_WRITE_INTERVAL_S = 0.5            # how often the dashboard state file is refreshed
ROAD_MAP_FILE = DATA_DIR / "road_map.json"  # road shape for the dashboard map (written at start)
ROAD_MAP_SPACING_M = 4.0
STEADY_STEP_S = 0.05                    # --steady-time: length of one simulation step
STATE_MAX_VEHICLES = 100                # vehicles listed in the state file
STAGE_ERROR_LOG_INTERVAL_S = 10.0       # a repeating stage error is logged at most this often
# CARLA's autopilot drives this tiny car badly: it was in 8 of 14 accidents of one run.
SPAWN_EXCLUDED = ("vehicle.micro.microlino",)
DEFAULT_BACKGROUND_VEHICLES = 25        # main.py default

# --- State file robustness ------------------------------------------
STATE_STALE_AFTER_S = 5.0               # dashboard: no update for this long = system not live
STATE_PUBLISH_RETRY_DELAY_S = 0.2       # pause between retries of the shutdown write
