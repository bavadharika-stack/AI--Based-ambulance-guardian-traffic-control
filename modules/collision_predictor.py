"""Sees accidents coming, a few seconds before they happen.

No machine learning: position, direction, speed, turning and size of every vehicle
are enough to work out where each one will be in the next moments. Following the
turn matters: in a bend, oncoming cars always point at each other for a moment.
  BEHIND    a vehicle closes in on one in its lane so fast that it would need
            hard braking (needed braking = closing speed^2 / (2 * gap))
  CROSSING  the outlines of two vehicles on crossing paths will overlap soon
For each risk one vehicle is chosen to slow down. The predictor also keeps score:
which real accidents it had seen coming, and how many near misses there were.
Pure logic, no CARLA.
"""

import math
from dataclasses import dataclass, replace

import config

BEHIND, CROSSING = "BEHIND", "CROSSING"
_STEP_S = 0.25


@dataclass(frozen=True)
class Risk:
    kind: str
    slow_id: int            # the vehicle that should slow down
    other_id: int
    seconds: float          # until contact if nobody reacts
    braking: float          # braking needed to avoid it (BEHIND only, else 0)

    @property
    def pair(self):
        return frozenset((self.slow_id, self.other_id))

    @property
    def near_miss(self):
        if self.kind == BEHIND:         # rolling up to a queue ends close to it, but gently
            return self.braking >= config.NEAR_MISS_BRAKING_MPS2
        return self.seconds <= config.NEAR_MISS_S


@dataclass(frozen=True)
class _Body:
    actor_id: int
    x: float
    y: float
    fx: float               # direction (unit vector)
    fy: float
    speed: float            # m/s
    length: float
    width: float
    category: str
    turn: float = 0.0       # rad/s

    def after(self, t):
        """The same vehicle t seconds from now if it keeps its speed and its turn."""
        angle = self.turn * t
        if abs(angle) < 1e-3:
            return replace(self, x=self.x + self.fx * self.speed * t,
                           y=self.y + self.fy * self.speed * t)
        sin, cos = math.sin(angle), math.cos(angle)
        ahead, aside = sin / self.turn * self.speed, (1 - cos) / self.turn * self.speed
        return replace(self, x=self.x + self.fx * ahead - self.fy * aside,
                       y=self.y + self.fy * ahead + self.fx * aside,
                       fx=self.fx * cos - self.fy * sin, fy=self.fy * cos + self.fx * sin)


def _overlap(a, b, t):
    """Do the outlines of two vehicles overlap t seconds from now?"""
    a, b = a.after(t), b.after(t)
    dx, dy = b.x - a.x, b.y - a.y
    for ax, ay in ((a.fx, a.fy), (-a.fy, a.fx), (b.fx, b.fy), (-b.fy, b.fx)):
        reach = sum(m.length / 2 * abs(m.fx * ax + m.fy * ay)
                    + m.width / 2 * abs(-m.fy * ax + m.fx * ay) for m in (a, b))
        if abs(dx * ax + dy * ay) >= reach:
            return False
    return True


def assess_pair(a, b):
    """The Risk between two bodies, or None."""
    dx, dy = b.x - a.x, b.y - a.y
    if math.hypot(dx, dy) > config.RISK_RANGE_M or max(a.speed, b.speed) < 1.5:
        return None
    alike = a.fx * b.fx + a.fy * b.fy
    if alike > 0.85:                                     # same direction
        rear, front = (a, b) if dx * a.fx + dy * a.fy > 0 else (b, a)
        dx, dy = front.x - rear.x, front.y - rear.y
        side = abs(-dx * rear.fy + dy * rear.fx)
        closing = rear.speed - front.speed * alike
        if side >= (rear.width + front.width) / 2 - 0.1 or closing <= config.RISK_MIN_CLOSING_MPS:
            return None
        gap = max(0.3, dx * rear.fx + dy * rear.fy - (rear.length + front.length) / 2)
        braking = closing * closing / (2 * gap)
        if braking < config.RISK_BRAKING_MPS2:
            return None
        return Risk(BEHIND, rear.actor_id, front.actor_id, round(gap / closing, 2),
                    round(braking, 1))
    # Oncoming traffic passes closely in every bend: only a very late look is reliable.
    horizon = config.NEAR_MISS_S if alike < -0.5 else config.RISK_CROSSING_S
    for step in range(1, int(horizon / _STEP_S) + 1):
        if _overlap(a, b, step * _STEP_S):
            if config.AMBULANCE_CATEGORY in (a.category, b.category):
                slow, other = (b, a) if a.category == config.AMBULANCE_CATEGORY else (a, b)
                if slow.speed < 1.5:
                    slow, other = other, slow
            else:
                slow, other = (a, b) if a.speed >= b.speed else (b, a)
            return Risk(CROSSING, slow.actor_id, other.actor_id, step * _STEP_S, 0.0)
    return None


class CollisionPredictor:
    def __init__(self):
        self.risks = []                # confirmed risks of the newest check
        self._candidates = set()       # crossings seen once: must be confirmed
        self._first_warned = {}        # pair -> time of the first warning of this episode
        self._last_warned = {}
        self._yaws = {}                # actor id -> (time, yaw, turn in rad/s)
        self._near = {}                # pair -> last time it was a near miss
        self.warnings = 0
        self.near_misses = 0
        self.accidents = 0             # between two vehicles
        self.foreseen = 0
        self._lead_sum = 0.0

    def _turn(self, vehicle, now):
        """How fast the vehicle is turning (rad/s), from its last two headings."""
        before = self._yaws.get(vehicle.actor_id)
        turn = 0.0
        if before is not None:
            elapsed = now - before[0]
            if elapsed <= 0:
                return before[2]
            if elapsed <= 1.0:
                change = (vehicle.yaw - before[1] + 180.0) % 360.0 - 180.0
                turn = max(-1.5, min(1.5, math.radians(change) / elapsed))
        self._yaws[vehicle.actor_id] = (now, vehicle.yaw, turn)
        return turn

    def update(self, vehicles, speeds, now):
        """vehicles: tracked vehicles; speeds: [VehicleSpeed]; returns the risks."""
        speed_of = {s.actor_id: s.speed_kmh / 3.6 for s in speeds}
        bodies = []
        for v in vehicles:
            if v.actor_id in speed_of and v.yaw is not None:
                yaw = math.radians(v.yaw)
                bodies.append(_Body(v.actor_id, v.x, v.y, math.cos(yaw), math.sin(yaw),
                                    speed_of[v.actor_id], v.length, v.width, v.category,
                                    self._turn(v, now)))
        self._yaws = {b.actor_id: self._yaws[b.actor_id] for b in bodies}
        found = [risk for i, a in enumerate(bodies) for b in bodies[i + 1:]
                 for risk in (assess_pair(a, b),) if risk]
        crossings = {risk.pair for risk in found if risk.kind == CROSSING}
        self.risks = [risk for risk in found
                      if risk.kind == BEHIND or risk.pair in self._candidates]
        self._candidates = crossings
        for risk in self.risks:
            pair = risk.pair
            if now - self._last_warned.get(pair, -1e9) > config.FORESEEN_WITHIN_S:
                self._first_warned[pair] = now
                self.warnings += 1
            self._last_warned[pair] = now
            if risk.near_miss:
                if now - self._near.get(pair, -1e9) > config.FORESEEN_WITHIN_S:
                    self.near_misses += 1
                self._near[pair] = now
        for pair in [p for p, t in self._last_warned.items() if now - t > 60]:
            for store in (self._last_warned, self._first_warned, self._near):
                store.pop(pair, None)
        return self.risks

    def note_accident(self, record, now):
        """Was this real accident seen coming? Returns the lead time or None."""
        if record.vehicle_2_id is None or not record.vehicle_2_type.startswith("vehicle."):
            return None
        self.accidents += 1
        pair = frozenset((record.vehicle_1_id, record.vehicle_2_id))
        if now - self._last_warned.get(pair, -1e9) > config.FORESEEN_WITHIN_S:
            return None
        lead = now - self._first_warned[pair]
        self.foreseen += 1
        self._lead_sum += lead
        return lead

    def score(self):
        return {"warnings": self.warnings, "near_misses": self.near_misses,
                "accidents": self.accidents, "foreseen": self.foreseen,
                "lead_s": round(self._lead_sum / self.foreseen, 1) if self.foreseen else None}


class SpeedAdvisor:
    """Turns risks into "slow down" messages and takes them back afterwards."""

    def __init__(self, set_slowdown):
        self._set = set_slowdown       # function(actor_id, percent below the limit)
        self._until = {}               # actor id -> warning valid until

    @property
    def warned_ids(self):
        return set(self._until)

    def update(self, risks, now, present_ids):
        for actor_id in [i for i in self._until if i not in present_ids]:
            del self._until[actor_id]                        # it left the simulation
        for risk in risks:
            if risk.slow_id not in present_ids:
                continue
            if risk.slow_id not in self._until:
                self._set(risk.slow_id, config.WARNING_SLOWDOWN_PCT)
            self._until[risk.slow_id] = now + config.WARNING_HOLD_S
        for actor_id in [i for i, until in self._until.items() if now >= until]:
            self._set(actor_id, 0.0)
            del self._until[actor_id]


def danger_spots(places, radius_m=None, minimum=None):
    """[(x, y, count)] where accidents keep happening, the worst first."""
    radius = config.DANGER_SPOT_RADIUS_M if radius_m is None else radius_m
    minimum = config.DANGER_SPOT_MIN_ACCIDENTS if minimum is None else minimum
    left, spots = list(places), []
    while left:
        groups = [[q for q in left if math.dist(p, q) <= radius] for p in left]
        best = max(groups, key=len)
        if len(best) < minimum:
            break
        spots.append((round(sum(p[0] for p in best) / len(best), 1),
                      round(sum(p[1] for p in best) / len(best), 1), len(best)))
        left = [p for p in left if p not in best]
    return spots
