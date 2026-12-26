"""Module 4 - Adaptive traffic signal control (with emergency-priority support).

Each intersection (a CARLA traffic-light group) is split into PHASES. All
lights of one phase show green together; lights of different phases never do.
The cycle is   GREEN -> YELLOW -> ALL_RED -> next phase GREEN   (round robin,
so no approach can be starved). Green length adapts to the number of vehicles
queued behind that phase's stop lines.

Emergency priority (Phase 6) is a REQUEST on top of that cycle, never an
override: the controller still runs the full yellow and all-red clearance
before the requested phase turns green. While a priority is held, the green of
that phase is renewed in blocks of priority_hold_s. See request_priority() and
release_priority().

Design:
  * Pure logic (phases, queue geometry, timing, state machine) has no CARLA
    dependency and is unit-tested offline with a fake driver.
  * CarlaLightDriver is the only class that touches real CARLA actors.
  * update() never sleeps; the caller passes the current time (seconds).
  * Safety invariant: at every moment, all non-red lights of an intersection
    belong to the same phase.
"""

import logging
import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

import config

logger = logging.getLogger(__name__)

RED, YELLOW, GREEN = "Red", "Yellow", "Green"
ST_GREEN, ST_YELLOW, ST_ALL_RED = "GREEN", "YELLOW", "ALL_RED"

_LATE_TOLERANCE_S = 1.0          # later than this -> re-anchor timing to "now"
_MAX_TRANSITIONS_PER_UPDATE = 8

Stop = Tuple[float, float, float]   # (x, y, yaw_degrees) of a stop waypoint


# --------------------------------------------------------------------------
# Data structures
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class SignalSettings:
    phase_mode: str = config.SIGNAL_PHASE_MODE
    yellow_s: float = config.SIGNAL_YELLOW_S
    all_red_s: float = config.SIGNAL_ALL_RED_S
    min_green_s: float = config.SIGNAL_MIN_GREEN_S
    max_green_s: float = config.SIGNAL_MAX_GREEN_S
    seconds_per_vehicle: float = config.SIGNAL_SECONDS_PER_QUEUED_VEHICLE
    queue_radius_m: float = config.SIGNAL_QUEUE_RADIUS_M
    queue_lateral_tol_m: float = config.SIGNAL_QUEUE_LATERAL_TOL_M
    queue_line_slack_m: float = config.SIGNAL_QUEUE_LINE_SLACK_M
    priority_hold_s: float = config.SIGNAL_PRIORITY_HOLD_S
    priority_min_green_s: float = config.SIGNAL_PRIORITY_MIN_GREEN_S
    priority_clear_s: float = config.SIGNAL_PRIORITY_CLEAR_S


@dataclass(frozen=True)
class LightInfo:
    light_id: int
    x: float
    y: float
    stops: Tuple[Stop, ...] = ()


@dataclass(frozen=True)
class Phase:
    index: int
    name: str
    light_ids: Tuple[int, ...]
    stops: Tuple[Stop, ...]


@dataclass
class Intersection:
    name: str
    lights: List[LightInfo]
    phases: List[Phase]


# --------------------------------------------------------------------------
# Pure helpers
# --------------------------------------------------------------------------
def axis_from_yaw(yaw_deg):
    """0 for roughly east-west headings, 1 for roughly north-south (CARLA yaw)."""
    return int(((yaw_deg + 45.0) % 180.0) // 90.0)


def build_phases(lights, mode=config.SIGNAL_PHASE_MODE):
    """Group an intersection's lights into phases.

    "axis": lights whose stop lines point along the same axis share a phase.
    "approach": every light is its own phase.
    Falls back to "approach" if any light has no stop waypoints.
    """
    if mode not in ("axis", "approach"):
        raise ValueError(f"Unknown signal phase mode: {mode!r}")
    ordered = sorted(lights, key=lambda light: light.light_id)

    use_axis = mode == "axis"
    if use_axis and not all(light.stops for light in ordered):
        logger.warning("Some lights have no stop waypoints; using one phase per light.")
        use_axis = False

    if use_axis:
        buckets = {}
        for light in ordered:
            buckets.setdefault(axis_from_yaw(light.stops[0][2]), []).append(light)
        groups = [(f"axis{axis}", buckets[axis]) for axis in sorted(buckets)]
    else:
        groups = [(f"light{light.light_id}", [light]) for light in ordered]

    return [Phase(index=index, name=name,
                  light_ids=tuple(light.light_id for light in members),
                  stops=tuple(stop for light in members for stop in light.stops))
            for index, (name, members) in enumerate(groups)]


def stop_offsets(vx, vy, stop):
    """Position of (vx, vy) relative to a stop line, in the lane's own frame.

    Returns (along, lateral): `along` > 0 means the point is that many metres
    BEHIND the stop line (on the approach side); `lateral` is the sideways
    distance from the lane's centre line.
    """
    sx, sy, yaw = stop
    heading = math.radians(yaw)
    fx, fy = math.cos(heading), math.sin(heading)
    dx, dy = vx - sx, vy - sy
    along = -(dx * fx + dy * fy)
    lateral = abs(-dx * fy + dy * fx)
    return along, lateral


def is_queued(vx, vy, stop, radius_m, lateral_tol_m, line_slack_m, vehicle_yaw=None):
    """True if a vehicle at (vx, vy) is waiting behind `stop` (x, y, yaw).

    A vehicle pointing away from the stop line (90 degrees or more off the lane
    direction, e.g. leaving in the opposite lane) is not queued. Without a
    heading (vehicle_yaw=None) only the position is checked.
    """
    if vehicle_yaw is not None and math.cos(math.radians(vehicle_yaw - stop[2])) <= 1e-9:
        return False
    along, lateral = stop_offsets(vx, vy, stop)
    return -line_slack_m <= along <= radius_m and lateral <= lateral_tol_m


def queued_count(phase, vehicles, settings):
    """Number of vehicles (objects with .x/.y, optional .yaw) queued for `phase` (each counted once)."""
    count = 0
    for vehicle in vehicles:
        if any(is_queued(vehicle.x, vehicle.y, stop, settings.queue_radius_m,
                         settings.queue_lateral_tol_m, settings.queue_line_slack_m,
                         getattr(vehicle, "yaw", None))
               for stop in phase.stops):
            count += 1
    return count


def _middle(stops):
    """One [x, y, yaw] for all the lanes of a light, for drawing it on a map."""
    return [round(sum(s[0] for s in stops) / len(stops), 1),
            round(sum(s[1] for s in stops) / len(stops), 1), round(stops[0][2])]


def green_time(queued, settings):
    """Green duration (s): minimum + per-vehicle bonus, capped at the maximum."""
    value = settings.min_green_s + settings.seconds_per_vehicle * queued
    return max(settings.min_green_s, min(settings.max_green_s, value))


# --------------------------------------------------------------------------
# One intersection
# --------------------------------------------------------------------------
class IntersectionController:
    """GREEN -> YELLOW -> ALL_RED state machine for one intersection."""

    def __init__(self, intersection, driver, settings):
        self.intersection = intersection
        self._driver = driver
        self._s = settings
        self.state = None                 # None = not under our control
        self.current_phase = -1
        self._state_end = 0.0
        self._green_s = 0.0
        self._green_start = 0.0
        self._priority = None             # phase index that must get/keep green
        self._last_queued = []
        self._light_states = {light.light_id: RED for light in intersection.lights}

    @property
    def priority_phase(self):
        """Index of the phase with an active priority request, or None."""
        return self._priority

    # -- low-level light changes ------------------------------------------
    def _set(self, light_id, state):
        self._driver.set_state(light_id, state)
        self._light_states[light_id] = state

    def _set_phase(self, phase_index, state):
        for light_id in self.intersection.phases[phase_index].light_ids:
            self._set(light_id, state)

    def _set_all(self, state):
        for light in self.intersection.lights:
            self._set(light.light_id, state)

    def _phase_name(self, index):
        if 0 <= index < len(self.intersection.phases):
            return self.intersection.phases[index].name
        return None

    def _event(self, t, name, **extra):
        event = {"time": t, "intersection": self.intersection.name,
                 "event": name, "phase": self._phase_name(self.current_phase)}
        event.update(extra)
        return event

    # -- control -------------------------------------------------------------
    def take_control(self, now, initial_states):
        """Safe takeover: green/yellow lights go yellow, everything else red."""
        any_active = False
        for light in self.intersection.lights:
            if initial_states.get(light.light_id) in (GREEN, YELLOW):
                self._set(light.light_id, YELLOW)
                any_active = True
            else:
                self._set(light.light_id, RED)
        self.current_phase = -1
        self._priority = None
        if any_active:
            self.state, self._state_end = ST_YELLOW, now + self._s.yellow_s
        else:
            self.state, self._state_end = ST_ALL_RED, now + self._s.all_red_s
        return [self._event(now, "TAKEOVER")]

    def reset(self):
        self.state = None
        self.current_phase = -1
        self._priority = None

    # -- emergency priority ----------------------------------------------------
    def request_priority(self, phase_index, now):
        """Ask for green on `phase_index` as soon as it is safe (idempotent).

        A running green of another phase is shortened, but never below
        priority_min_green_s; the normal yellow and all-red clearance still
        run before the requested phase turns green.
        """
        if not 0 <= phase_index < len(self.intersection.phases):
            raise ValueError(f"{self.intersection.name} has no phase {phase_index}")
        if self.state is None:
            return []
        already = self._priority == phase_index
        self._priority = phase_index
        if self.state == ST_GREEN and self.current_phase != phase_index:
            cut = max(now, self._green_start + self._s.priority_min_green_s)
            self._state_end = min(self._state_end, cut)
        if already:
            return []
        return [self._event(now, "PRIORITY_REQUESTED",
                            target_phase=self._phase_name(phase_index))]

    def release_priority(self, now):
        """Withdraw the priority request; the held green ends after priority_clear_s."""
        if self._priority is None:
            return []
        held = self._priority
        self._priority = None
        if self.state == ST_GREEN and self.current_phase == held:
            self._state_end = min(self._state_end, now + self._s.priority_clear_s)
        return [self._event(now, "PRIORITY_RELEASED",
                            released_phase=self._phase_name(held))]

    # -- state machine -----------------------------------------------------------
    def update(self, now, vehicles):
        """Advance the state machine to `now`; returns a list of event dicts."""
        events = []
        for _ in range(_MAX_TRANSITIONS_PER_UPDATE):
            if self.state is None or now < self._state_end:
                break
            late = now - self._state_end
            t = self._state_end if late <= _LATE_TOLERANCE_S else now
            events.append(self._advance(t, vehicles))
        return events

    def _advance(self, t, vehicles):
        s = self._s
        phases = self.intersection.phases
        if self.state == ST_GREEN:
            if self._priority is not None and self._priority == self.current_phase:
                # An emergency vehicle still needs this green: renew it.
                self._state_end = t + s.priority_hold_s
                return self._event(t, "PRIORITY_HOLD", hold_s=s.priority_hold_s)
            self._set_phase(self.current_phase, YELLOW)
            self.state, self._state_end = ST_YELLOW, t + s.yellow_s
            return self._event(t, "YELLOW")
        if self.state == ST_YELLOW:
            self._set_all(RED)
            self.state, self._state_end = ST_ALL_RED, t + s.all_red_s
            return self._event(t, "ALL_RED")
        # ALL_RED finished -> the next phase gets green
        self._last_queued = [queued_count(phase, vehicles, s) for phase in phases]
        if self._priority is not None:
            nxt = self._priority
            self._green_s = s.priority_hold_s
        else:
            nxt = (self.current_phase + 1) % len(phases)
            self._green_s = green_time(self._last_queued[nxt], s)
        self._set_phase(nxt, GREEN)
        self.current_phase = nxt
        self._green_start = t
        self.state, self._state_end = ST_GREEN, t + self._green_s
        return self._event(t, "GREEN", green_s=self._green_s,
                           queued=list(self._last_queued),
                           priority=self._priority is not None)

    def snapshot(self, now):
        return {"intersection": self.intersection.name, "state": self.state,
                "phase": self._phase_name(self.current_phase),
                "seconds_left": max(0.0, self._state_end - now),
                "green_s": self._green_s, "queued": list(self._last_queued),
                "priority_phase": self._phase_name(self._priority)
                if self._priority is not None else None,
                "lights": dict(self._light_states),
                "phases": [{"name": phase.name, "lights": list(phase.light_ids)}
                           for phase in self.intersection.phases],
                "stops": {light.light_id: _middle(light.stops)
                          for light in self.intersection.lights if light.stops}}


# --------------------------------------------------------------------------
# All intersections
# --------------------------------------------------------------------------
class SignalManager:
    """Controls every intersection through a `driver` (real CARLA or a fake)."""

    def __init__(self, intersections, driver, settings=None):
        self._settings = settings or SignalSettings()
        self._driver = driver
        self.intersections = list(intersections)
        self._controllers = [IntersectionController(i, driver, self._settings)
                             for i in self.intersections if i.phases]
        self._by_name = {c.intersection.name: c for c in self._controllers}
        self._active = False

    @property
    def active(self):
        return self._active

    def take_control(self, now, initial_states=None):
        states = initial_states if initial_states is not None else self._driver.read_states()
        self._driver.freeze_all(True)
        events = []
        for controller in self._controllers:
            events += controller.take_control(now, states)
        self._active = True
        logger.info("Signal control taken over: %d intersections", len(self._controllers))
        return events

    def update(self, now, vehicles):
        if not self._active:
            return []
        vehicles = list(vehicles)
        events = []
        for controller in self._controllers:
            events += controller.update(now, vehicles)
        for event in events:
            logger.debug("signal event: %s", event)
        return events

    def request_priority(self, intersection_name, phase_index, now):
        """Request green for a phase of one intersection (see the controller)."""
        controller = self._by_name.get(intersection_name)
        if controller is None or not self._active:
            return []
        return controller.request_priority(phase_index, now)

    def release_priority(self, intersection_name, now):
        controller = self._by_name.get(intersection_name)
        if controller is None or not self._active:
            return []
        return controller.release_priority(now)

    def release(self):
        """Hand the lights back to CARLA's own cycle."""
        if not self._active:
            return
        groups = [[light.light_id for light in i.lights] for i in self.intersections]
        self._driver.release(groups)
        for controller in self._controllers:
            controller.reset()
        self._active = False
        logger.info("Signal control released to CARLA")

    def snapshot(self, now):
        return [controller.snapshot(now) for controller in self._controllers]


# --------------------------------------------------------------------------
# Real CARLA adapter (only code here that touches CARLA)
# --------------------------------------------------------------------------
class CarlaLightDriver:
    """Adapter between the controllers and real carla.TrafficLight actors."""

    def __init__(self, lights):
        import carla
        self._carla = carla
        self._lights = dict(lights)       # light_id -> carla.TrafficLight

    def read_states(self):
        return {light_id: str(light.get_state())
                for light_id, light in self._lights.items()}

    def freeze_all(self, frozen):
        for light in self._lights.values():
            light.freeze(frozen)

    def set_state(self, light_id, state):
        self._lights[light_id].set_state(getattr(self._carla.TrafficLightState, state))

    def release(self, groups):
        self.freeze_all(False)
        for light_ids in groups:
            for light_id in light_ids:
                if light_id in self._lights:
                    self._lights[light_id].reset_group()
                    break


def discover_intersections(world, mode=config.SIGNAL_PHASE_MODE):
    """Build Intersection objects from the world's traffic-light groups.

    Returns (intersections, actors) where actors maps light id -> carla actor.
    """
    actors = {actor.id: actor for actor in world.get_actors().filter("traffic.traffic_light*")}
    group_keys = set()
    for actor in actors.values():
        group_keys.add(tuple(sorted(t.id for t in actor.get_group_traffic_lights())))

    intersections = []
    for number, key in enumerate(sorted(group_keys), start=1):
        infos = []
        for light_id in key:
            actor = actors.get(light_id)
            if actor is None:
                continue
            location = actor.get_location()
            stops = tuple((wp.transform.location.x, wp.transform.location.y,
                           wp.transform.rotation.yaw)
                          for wp in actor.get_stop_waypoints())
            infos.append(LightInfo(light_id, location.x, location.y, stops))
        intersections.append(Intersection(f"INT-{number}", infos, build_phases(infos, mode)))
    return intersections, actors