"""The "Simple view" of the dashboard: the live state told in everyday language.

Pure functions that turn the state dict and the CSV logs into sentences and one
HTML page. The page is sent as a single block, so it is quick to draw and cannot
be half out of date. Everything taken from the data is escaped.
"""

import base64
import json
import math
from html import escape

import pandas as pd

from dashboard import helpers
from modules.collision_predictor import danger_spots
from dashboard.registry import number_plate, owner_name, thing_name, vehicle_name

BLUE, RED, AMBER, GREEN, GREY = "#2a78d6", "#c62f2f", "#b26a00", "#0b7a0b", "#6b6a66"
ICONS = {"car": "&#128663;", "bus": "&#128652;", "truck": "&#128666;",
         "ambulance": "&#128657;", "police": "&#128659;", "two_wheeler": "&#127949;"}
KIND_ORDER = {"ambulance": 0, "police": 1, "bus": 2, "truck": 3}
KIND_WORDS = {"car": "Car", "bus": "Bus or van", "truck": "Truck", "ambulance": "Ambulance",
              "police": "Police car", "two_wheeler": "Two-wheeler"}
ROADS = {"axis0": "East-West road", "axis1": "North-South road"}
LEVELS = {"LOW": ("Light", "Plenty of free road."),
          "MEDIUM": ("Normal", "Busy, but moving."),
          "HIGH": ("Heavy", "Crowded or slow. Expect waiting.")}
SEVERITY = {"MINOR": "Small bump", "MODERATE": "Medium crash", "SEVERE": "Serious crash"}
LIGHTS = {"Green": ("&#128994;", "GO", GREEN), "Yellow": ("&#128993;", "SLOW", AMBER),
          "Red": ("&#128308;", "STOP", RED)}

LIGHT_FILL = {"Green": "#12a312", "Yellow": "#fac400", "Red": "#e02b2b"}


# -- words -----------------------------------------------------------------------
def junction_name(name):
    """'INT-3' -> 'Junction 3'."""
    text = str(name or "")
    return f"Junction {text[4:]}" if text.startswith("INT-") else (text or "a junction")


def road_name(phase):
    return ROADS.get(phase, f"Road {phase}")


def clock(stamp):
    when = pd.to_datetime(stamp, errors="coerce")
    return "" if pd.isna(when) else when.strftime("%I:%M:%S %p").lstrip("0")


def day_and_clock(stamp):
    when = pd.to_datetime(stamp, errors="coerce")
    return "an unknown time" if pd.isna(when) else when.strftime("%d %b, ") + clock(stamp)


def plural(count, word):
    return f"{count} {word}" if count == 1 else f"{count} {word}s"


def doing_now(vehicle):
    if vehicle.get("state") == "STOPPED":
        return ("Stopped for a while" if vehicle.get("long_stopped") else "Waiting")
    return "Moving slowly" if vehicle.get("state") == "SLOW" else "Driving"


def headline(state, status):
    """(colour, title, sentence) for the banner."""
    if status == helpers.NO_DATA:
        return GREY, "Nothing to show yet", "Start the traffic system and this page fills itself."
    if status == helpers.STOPPED:
        return (GREY, "The traffic system is switched off",
                f"You are looking at how the last run ended, on "
                f"{day_and_clock(state.get('updated_at'))}.")
    if status == helpers.STALE:
        return (RED, "No news from the traffic system",
                f"The last message came on {day_and_clock(state.get('updated_at'))}. "
                "It may have been closed or got stuck.")
    summary = helpers.traffic_summary(state)
    level = LEVELS.get(summary["density"], ("Unknown", ""))[0].lower()
    text = (f"{plural(summary['vehicle_count'], 'vehicle')} on the road, traffic is {level}, "
            f"average speed {summary['average_speed_kmh']:.0f} km/h.")
    if helpers.priority_lines(state):
        return RED, "Live: making way for an ambulance", text
    return GREEN, "Live: everything is running", text


def ambulance_sentences(state):
    granted = {g["intersection"] for g in (state.get("emergency") or {}).get("granted") or []}
    lines = []
    for item in state.get("ambulances") or []:
        where, distance = item.get("intersection"), item.get("distance_m")
        if not where or distance is None:
            lines.append("An ambulance is on the road, but not near a junction.")
            continue
        verb = {"APPROACHING": "is driving towards", "MOVING_AWAY": "is driving away from",
                "STATIONARY": "is standing near"}.get(item.get("trend"), "is near")
        text = f"The ambulance {verb} {junction_name(where)}, {distance:.0f} m away."
        if where in granted:
            text += " It gets the green light there and the other road has to wait."
        lines.append(text)
    for name in sorted(granted - {i.get("intersection") for i in state.get("ambulances") or []}):
        lines.append(f"{junction_name(name)} is being kept clear for the ambulance.")
    return lines


def guardian_sentence(situation, helping=True):
    """What is in the ambulance's way, and what is being done about it."""
    kind, count = situation.get("obstacle"), situation.get("vehicles") or 0
    cause = vehicle_name(situation.get("cause_type"))
    if kind == "CRASH":
        return (f"A crashed {cause} is in its way. "
                + ("It will be towed away quickly." if helping else "Nobody makes room for it."))
    if kind == "JUNCTION":
        return (f"A {cause} is blocking {junction_name(situation.get('junction'))}. "
                + ("It will be moved if it stays there." if helping else
                   "Nobody makes room for it."))
    if kind == "QUEUE":
        return (f"{plural(count, 'slow vehicle')} in front of it, the first "
                f"{situation.get('metres')} m away. "
                + ("Their light is turned green early so they can drive on." if helping
                   else "It has to wait with them."))
    return "The road in front of it is free."


REASONS = {"QUEUE": "behind other vehicles", "CRASH": "behind a crash",
           "JUNCTION": "at a blocked junction", "NONE": "for other reasons, such as a red light"}


def report_sentence(report):
    if not report or not report.get("seconds"):
        return ""
    minutes = report["seconds"] / 60
    text = (f"In this run the ambulance drove {report['metres'] / 1000:.1f} km in {minutes:.1f} "
            f"minutes, on average {report['average_kmh']:.0f} km/h. ")
    if report["stopped_s"] < 1:
        return text + "It never had to stop."
    parts = [f"{s:.0f} s {REASONS.get(k, 'for other reasons')}"
             for k, s in sorted(report["stopped_by"].items(), key=lambda i: -i[1]) if s >= .5]
    return text + (f"It stood still for {report['stopped_s']:.0f} seconds: "
                   + ", ".join(parts) + ".")


def decision_sentence(decision):
    """Why a road got its green light, in one sentence."""
    road, waiting = decision.get("road"), decision.get("waiting") or {}
    own = waiting.get(road, 0)
    others = sum(n for name, n in waiting.items() if name != road)
    place, green = junction_name(decision.get("junction")), decision.get("green_s")
    if decision.get("ambulance"):
        return (f"{place}: the {road_name(road)} is green because the ambulance is coming. "
                f"{plural(others, 'vehicle')} on the other road must wait.")
    if not own:
        return (f"{place}: the {road_name(road)} got only {green} s, the shortest time, "
                "because nobody was waiting there.")
    return (f"{place}: the {road_name(road)} got {green} s because "
            f"{plural(own, 'vehicle')} waited there ({others} on the other road).")


def risk_sentence(risk, vehicles, acting=True):
    """One predicted accident in plain words. vehicles: {actor id: state entry}."""
    slow, other = (vehicle_name((vehicles.get(risk.get(k)) or {}).get("type_id"))
                   for k in ("slow_id", "other_id"))
    if risk.get("kind") == "BEHIND":
        text = f"The {slow} is coming up too fast behind the {other}."
    else:
        text = f"The {slow} and the {other} are about to cross each other's path."
    text += f" Without a reaction they touch in about {max(risk.get('seconds') or 0, .5):.0f} s."
    return text + (" It was told to slow down." if acting else " Nobody is warned in this run.")


def safety_sentence(score):
    """How well the prediction did in this run."""
    if not score:
        return ""
    text = (f"In this run: {plural(score.get('warnings', 0), 'warning')} and "
            f"{plural(score.get('near_misses', 0), 'near miss').replace('misss', 'misses')}. ")
    accidents, foreseen = score.get("accidents", 0), score.get("foreseen", 0)
    if not accidents:
        return text + "No two vehicles hit each other."
    text += f"{plural(accidents, 'accident')} between vehicles, {foreseen} of them seen coming"
    lead = score.get("lead_s")
    return text + (f", on average {lead:.1f} s before." if lead is not None else ".")


def accident_places(accidents):
    if accidents is None or accidents.empty or not {"x", "y"} <= set(accidents.columns):
        return []
    return [(float(x), float(y)) for x, y in zip(accidents["x"], accidents["y"])
            if not (pd.isna(x) or pd.isna(y))]


def comparison_html(result, factor="ambulance_help"):
    """The proof: the same traffic with and without one feature."""
    if not result:
        return ("<p>Not measured yet. Double-click <b>start_comparison.bat</b> in the project "
                "folder and choose it there: the same traffic runs with and without it.</p>")
    speed, stop, other = (result["ambulance_kmh"], result["ambulance_stopped_pct"],
                          result["others_kmh"])
    if factor == "ambulance_help":
        lines = (("Ambulance average speed", speed, " km/h"),
                 ("Ambulance standing still", stop, " %"),
                 ("Other vehicles, average speed", other, " km/h"))
        note = (f"The ambulance was faster with the help in {result['faster_in']} of "
                f"{result['pairs']} comparisons.")
    else:
        lines = (("Near misses per run", result["near_misses"], ""),
                 ("Accidents per run", result["accidents"], ""),
                 ("Average speed of other vehicles", other, " km/h"))
        note = (f"There were fewer near misses with the prevention in {result['safer_in']} of "
                f"{result['pairs']} comparisons.")
    rows = "".join(f"<tr><td>{label}</td><td><b>{v['with']:g}{unit}</b></td>"
                   f"<td>{v['without']:g}{unit}</td></tr>"
                   for label, v, unit in lines)
    if result.get("to_repeat"):
        note += (f" {plural(result['to_repeat'], 'run')} still missing: start_comparison.bat, "
                 "choice 3, repeats only that.")
    if not result["enough"]:
        note += " That is too few to be sure: it may be luck."
    return ("<table><tr><th></th><th>With the help</th><th>Without</th></tr>"
            f"{rows}</table><p>{note}</p>")


def light_rows(snap):
    """[(road, colour)] for one junction, read from the real lights."""
    lights = {str(k): v for k, v in (snap.get("lights") or {}).items()}
    rows = []
    for phase in snap.get("phases") or []:
        colours = {lights.get(str(i)) for i in phase.get("lights") or []}
        colour = next((c for c in ("Green", "Yellow", "Red") if c in colours), None)
        if colour:
            rows.append((road_name(phase.get("name")), colour))
    return rows


def light_note(snap):
    seconds = math.ceil(float(snap.get("seconds_left") or 0.0))
    if snap.get("priority_phase"):
        return "Making way for the ambulance"
    if snap.get("state") == "GREEN":
        return f"Changes in about {seconds} s"
    if snap.get("state") == "YELLOW":
        return "About to turn red"
    return "All roads wait a moment so the junction can empty"


def nearest_junction(x, y, junctions):
    best = None
    try:
        for name, (jx, jy) in (junctions or {}).items():
            distance = math.hypot(float(x) - jx, float(y) - jy)
            if best is None or distance < best[0]:
                best = (distance, name)
    except (TypeError, ValueError):
        return ""
    if best is None or math.isnan(best[0]):
        return ""
    return (f"at {junction_name(best[1])}" if best[0] <= 30
            else f"about {round(best[0], -1):.0f} m from {junction_name(best[1])}")


def _who(type_id, actor_id, category):
    if not str(type_id).startswith("vehicle."):
        return thing_name(type_id)
    owner = "" if pd.isna(actor_id) else f" ({owner_name(actor_id, category, type_id)})"
    return vehicle_name(type_id) + owner


def accident_sentence(row, junctions=None):
    """One accident record (dict) in one sentence."""
    first = _who(row.get("vehicle_1_type"), row.get("vehicle_1_id"), row.get("vehicle_1_category"))
    second = _who(row.get("vehicle_2_type"), row.get("vehicle_2_id"), row.get("vehicle_2_category"))
    place = nearest_junction(row.get("x"), row.get("y"), junctions)
    # The log does not say who caused a crash between two vehicles, so neither do we.
    both = str(row.get("vehicle_2_type")).startswith("vehicle.")
    what = f"{first} and {second} collided" if both else f"{first} hit {second}"
    return what + (f", {place}." if place else ".")


def event_sentence(alert, junctions=None):
    """(icon, sentence) for one alert, or None if it adds nothing for a reader."""
    details = alert.get("details") or {}
    kind, junction = alert.get("kind"), junction_name(details.get("intersection"))
    if kind == "ACCIDENT":
        label = SEVERITY.get(details.get("severity"), "Accident")
        return "&#128165;", f"{label}: {accident_sentence(details, junctions)}"
    if kind == "VEHICLE_TOWED":
        if details.get("blocked_junction"):
            return "&#128736;", (f"{vehicle_name(details.get('type_id'))} was blocking "
                                f"{junction_name(details['blocked_junction'])} and was moved away.")
        return "&#128736;", (f"{vehicle_name(details.get('type_id'))} could not move after its "
                            "accident and was towed away.")
    if kind == "EMERGENCY_PRIORITY":
        if details.get("event") == "EMERGENCY_PRIORITY_ACTIVATED":
            text = f"Ambulance coming: {junction} was asked to give it a green light."
            queue = details.get("queue_ahead") or 0
            if queue:
                text += (f" {plural(queue, 'vehicle')} stood in its way, so the road is "
                         "emptied first.")
            return "&#128657;", text
        if details.get("reason") == "shutdown":
            return "&#9209;", f"The system was switched off while {junction} was helping the ambulance."
        if details.get("reason") == "cleared":
            return "&#9989;", f"The ambulance passed {junction}. Its lights work normally again."
        return "&#9989;", f"{junction} went back to normal lights."
    return None


def speed_sentence(history):
    if history.empty:
        return ""
    speeds = pd.to_numeric(history["avg_speed_kmh"], errors="coerce").dropna()
    if speeds.empty:
        return ""
    third = max(1, len(speeds) // 3)
    change = speeds.tail(third).mean() - speeds.head(third).mean()
    trend = ("Traffic got faster during the run." if change > 2 else
             "Traffic got slower during the run." if change < -2 else
             "Traffic kept about the same pace during the run.")
    return (f"{trend} The average was {speeds.mean():.0f} km/h, the slowest moment "
            f"{speeds.min():.0f} km/h and the fastest {speeds.max():.0f} km/h.")


# -- pictures (SVG inside an <img>, which the page is allowed to show) ------------------
def _image(svg, alt):
    data = base64.b64encode(svg.encode("utf-8")).decode("ascii")
    return f'<img alt="{escape(alt, quote=True)}" src="data:image/svg+xml;base64,{data}">'


def road_lines(points, reach=6.0):
    """Join road points (one per 4 m of lane) into lines, so roads look smooth."""
    left = {tuple(p) for p in points}
    cells = {}
    for p in left:
        cells.setdefault((int(p[0] // reach), int(p[1] // reach)), []).append(p)

    def near(point):
        cx, cy = int(point[0] // reach), int(point[1] // reach)
        for ix in (cx - 1, cx, cx + 1):
            for iy in (cy - 1, cy, cy + 1):
                for q in cells.get((ix, iy), ()):
                    dx, dy = q[0] - point[0], q[1] - point[1]
                    gap = math.hypot(dx, dy)
                    if q in left and .1 < gap <= reach:
                        yield q, dx / gap, dy / gap, gap

    def walk(point, direction, limit):
        """Follow the lane straight on from `point`."""
        line, seen = [], {point}
        while len(line) < limit:
            ahead = [(dx * direction[0] + dy * direction[1] - gap / 50, q, (dx, dy))
                     for q, dx, dy, gap in near(point) if q not in seen
                     and dx * direction[0] + dy * direction[1] > .9]
            if not ahead:
                break
            _, point, direction = max(ahead)
            seen.add(point)
            line.append(point)
        return line

    lines = []
    for start in sorted(left):
        if start not in left:
            continue
        # The neighbour with the longest way ahead is on the same lane, not beside it.
        tries = [(len(walk(start, (dx, dy), 12)), -gap, (dx, dy))
                 for _, dx, dy, gap in near(start)]
        line = [start]
        if tries:
            direction = max(tries)[2]
            back = walk(start, (-direction[0], -direction[1]), 10 ** 6)
            line = back[::-1] + line
            left.difference_update(back)
            line += walk(start, direction, 10 ** 6)
        left.difference_update(line)
        lines.append(line)
    return lines


def road_path(points):
    """The roads as one SVG path (slow to work out, so the page keeps the result)."""
    return "".join("M" + "L".join(f"{x:g} {y:g}" for x, y in line)
                   + ("h.01" if len(line) == 1 else "") for line in road_lines(points))


def _marker(kind, x, y, size, extra=None):
    """One map symbol. The key under the map uses the same drawings."""
    if kind == "ambulance":
        arm = size * .55
        return (f'<circle cx="{x}" cy="{y}" r="{size:.2f}" fill="{RED}" stroke="#fff" '
                f'stroke-width="{size * .22:.2f}"/><path d="M{x - arm:.2f} {y}h{2 * arm:.2f}'
                f'M{x} {y - arm:.2f}v{2 * arm:.2f}" stroke="#fff" stroke-width="{size * .36:.2f}"/>')
    if kind == "warned":                        # a ring around a vehicle that was warned
        return (f'<circle cx="{x}" cy="{y}" r="{size:.2f}" fill="none" stroke="#e8590c" '
                f'stroke-width="{size * .28:.2f}"/>')
    if kind == "danger":
        return (f'<circle cx="{x}" cy="{y}" r="{size:.2f}" fill="#f59a00" fill-opacity=".35" '
                f'stroke="#b35c00" stroke-width="{size * .1:.2f}" '
                f'stroke-dasharray="{size * .4:.2f} {size * .25:.2f}"/>')
    if kind == "junction":                      # extra: its number
        return (f'<circle cx="{x}" cy="{y}" r="{size:.2f}" fill="#3d3c39" stroke="#fff" '
                f'stroke-width="{size * .15:.2f}"/><text x="{x}" y="{y + size * .45:.2f}" '
                f'font-size="{size * 1.3:.2f}" font-weight="700" text-anchor="middle" '
                f'fill="#fff">{escape(str(extra))}</text>')
    if kind in ("moving", "waiting"):
        fill, edge = (BLUE, "#123f78") if kind == "moving" else ("#fff", BLUE)
        if extra is None:
            shape = f'<circle r="{size * .7:.2f}"'
        else:                                   # extra: its heading, drawn as an arrow
            s = size
            shape = (f'<path transform="rotate({extra:g})" d="M{s:.2f} 0L{-.8 * s:.2f} {.72 * s:.2f}'
                     f'L{-.4 * s:.2f} 0L{-.8 * s:.2f} {-.72 * s:.2f}Z" stroke-linejoin="round"')
        return (f'<g transform="translate({x} {y})">{shape} fill="{fill}" stroke="{edge}" '
                f'stroke-width="{size * .24:.2f}"/></g>')
    if kind == "crash":
        spikes = " ".join(f"{x + size * r * math.cos(a):.2f},{y + size * r * math.sin(a):.2f}"
                          for a, r in ((math.pi * i / 8, 1.25 if i % 2 else .6) for i in range(16)))
        return (f'<polygon points="{spikes}" fill="#f59a00" stroke="#7a2e00" '
                f'stroke-width="{size * .12:.2f}"/>')
    colour, s = LIGHT_FILL[kind], size          # traffic lights: shape AND colour differ
    if kind == "Green":
        shape = f'<circle cx="{x}" cy="{y}" r="{s * .8:.2f}"'
    elif kind == "Red":
        shape = (f'<rect x="{x - s * .72:.2f}" y="{y - s * .72:.2f}" width="{s * 1.44:.2f}" '
                 f'height="{s * 1.44:.2f}"')
    else:
        shape = f'<path d="M{x} {y - s:.2f}L{x + s:.2f} {y + s * .75:.2f}H{x - s:.2f}Z"'
    return f'{shape} fill="{colour}" stroke="#1d1d1b" stroke-width="{s * .2:.2f}"/>'


def _label(text, x, y, size, fill, box):
    """A name on a coloured plate, centred at (x, y) and kept inside the picture."""
    width, height = len(text) * size * .56 + size, size * 1.5
    x = min(max(x, box[0] + width / 2 + 1), box[2] - width / 2 - 1)
    y = min(max(y, box[1] + height / 2 + 1), box[3] - height / 2 - 1)
    return (f'<rect x="{x - width / 2:.1f}" y="{y - height / 2:.1f}" width="{width:.1f}" '
            f'height="{height:.1f}" rx="{height * .3:.1f}" fill="{fill}"/>'
            f'<text x="{x:.1f}" y="{y + size * .35:.1f}" font-size="{size:.1f}" font-weight="600" '
            f'text-anchor="middle" fill="#fff">{escape(text)}</text>')


def recent_crashes(state, seconds=60):
    """[(x, y)] of the accidents in the last minute before the state was written."""
    now = pd.to_datetime(state.get("updated_at"), errors="coerce")
    found = []
    for alert in (state.get("alerts") or {}).get("recent") or []:
        details = alert.get("details") or {}
        when = pd.to_datetime(alert.get("timestamp"), errors="coerce")
        if (alert.get("kind") == "ACCIDENT" and details.get("x") is not None
                and not pd.isna(now) and not pd.isna(when)
                and 0 <= (now - when).total_seconds() <= seconds):
            found.append((details["x"], details["y"]))
    return found


def map_image(state, roads, spots=()):
    """roads: the text made by road_path(), or a list of points."""
    vehicles = [v for v in state.get("vehicles") or []
                if v.get("x") is not None and v.get("y") is not None]
    if not vehicles:
        return ""
    path = roads if isinstance(roads, str) else road_path(roads or [])
    numbers = [float(n) for n in path.replace("h.01", "").replace("M", " ").replace("L", " ").split()]
    junctions = state.get("junctions") or {}
    xs = [v["x"] for v in vehicles] + [p[0] for p in junctions.values()] + numbers[::2]
    ys = [v["y"] for v in vehicles] + [p[1] for p in junctions.values()] + numbers[1::2]
    box = (min(xs) - 9, min(ys) - 9, max(xs) + 9, max(ys) + 9)
    size = max(box[2] - box[0], box[3] - box[1]) / 100     # drawing unit: 1 % of the map
    parts = []
    if path:
        for colour, width in (("#b9b8b1", 6.4), ("#dedcd5", 5.2)):       # kerb, then surface
            parts.append(f'<path d="{path}" stroke="{colour}" stroke-width="{width}" '
                         'stroke-linecap="round" stroke-linejoin="round" fill="none"/>')
    parts += [_marker("danger", x, y, size * 4) for x, y, _ in spots]
    for name, (x, y) in junctions.items():
        parts.append(_marker("junction", x, y, size * 2.3, str(name).replace("INT-", "")))
    for snap in state.get("signals") or []:
        if snap.get("state"):
            for light_id, (x, y, _yaw) in (snap.get("stops") or {}).items():
                colour = (snap.get("lights") or {}).get(light_id)
                if colour in LIGHT_FILL:
                    parts.append(_marker(colour, x, y, size * 1.5))
    for v in vehicles:
        if v.get("category") != "ambulance":
            kind = "waiting" if v.get("state") == "STOPPED" else "moving"
            parts.append(_marker(kind, v["x"], v["y"], size * 1.55, v.get("yaw")))
    warned = set((state.get("safety") or {}).get("warned") or [])
    parts += [_marker("warned", v["x"], v["y"], size * 2.4) for v in vehicles
              if v.get("actor_id") in warned]
    parts += [_marker("crash", x, y, size * 2) for x, y in recent_crashes(state)]
    for v in vehicles:
        if v.get("category") == "ambulance":
            parts.append(_marker("ambulance", v["x"], v["y"], size * 2))
            parts.append(_label("Ambulance", v["x"], v["y"] + size * 4.2, size * 2, RED, box))
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" font-family="sans-serif" '
           f'viewBox="{box[0]:.0f} {box[1]:.0f} {box[2] - box[0]:.0f} {box[3] - box[1]:.0f}">'
           + "".join(parts) + "</svg>")
    return _image(svg, "Map of the town with every vehicle")


def map_key():
    """The explanation under the map, drawn with the map's own symbols."""
    items = (("moving", "Driving (points where it is going)"), ("waiting", "Standing still"),
             ("ambulance", "Ambulance"), ("junction", "Junction number"), ("Green", "Light is green: go"),
             ("Yellow", "Light is yellow: slow down"), ("Red", "Light is red: stop"),
             ("crash", "Accident in the last minute"),
             ("warned", "Warned: slow down, crash risk"),
             ("danger", "Danger spot: accidents keep happening here"))
    out = []
    for kind, words in items:
        svg = ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" width="24" height="24">'
               + _marker(kind, 12, 12, 9, 1 if kind == "junction" else 0) + "</svg>")
        out.append(f"<span>{_image(svg, '')} {escape(words)}</span>")
    return ('<div class="key">' + "".join(out).replace("<img ", '<img class="sign" ')
            + "</div>")


def map_sentence(state):
    """What the map shows, in words."""
    vehicles = state.get("vehicles") or []
    waiting = [v for v in vehicles if v.get("state") == "STOPPED"]
    driving = plural(len(vehicles) - len(waiting), "vehicle")
    text = f"{driving} driving and {len(waiting)} standing still."
    crowd = {}
    for v in waiting:
        near = [(math.hypot(v["x"] - x, v["y"] - y), name)
                for name, (x, y) in (state.get("junctions") or {}).items()
                if v.get("x") is not None]
        if near and min(near)[0] <= 60:
            crowd[min(near)[1]] = crowd.get(min(near)[1], 0) + 1
    if crowd:
        name = max(sorted(crowd), key=crowd.get)
        if crowd[name] >= 3:
            text += f" The longest wait is at {junction_name(name)}, with {crowd[name]} vehicles."
    return text


def speed_image(history):
    if len(history) < 2:
        return ""
    speeds = pd.to_numeric(history["avg_speed_kmh"], errors="coerce")
    minutes = (history.index - history.index[0]).total_seconds() / 60
    data = [(m, s) for m, s in zip(minutes, speeds) if not pd.isna(s)]
    if len(data) < 2 or data[-1][0] <= 0:
        return ""
    ceiling = max(10, math.ceil(max(s for _, s in data) / 10) * 10)
    width, height, x0, y0 = 760, 190, 62, 14
    def px(m): return x0 + m / data[-1][0] * (width - x0 - 16)
    def py(s): return y0 + (1 - s / ceiling) * (height - y0 - 30)
    parts = []
    for value in (0, ceiling // 2, ceiling):
        parts.append(f'<path d="M{x0} {py(value):.1f}H{width - 16}" stroke="#e4e3de"/>'
                     f'<text x="{x0 - 8}" y="{py(value) + 4:.1f}" text-anchor="end">{value} km/h</text>')
    parts.append(f'<text x="{x0}" y="{height - 8}">start</text>'
                 f'<text x="{width - 16}" y="{height - 8}" text-anchor="end">'
                 f'{data[-1][0]:.0f} min later</text>')
    line = "L".join(f"{px(m):.1f} {py(s):.1f}" for m, s in data)
    parts.append(f'<path d="M{line}" fill="none" stroke="{BLUE}" stroke-width="2" '
                 'stroke-linejoin="round"/>')
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" '
           f'font-family="sans-serif" font-size="12" fill="#52514e">{"".join(parts)}</svg>')
    return _image(svg, "Average speed during the run")


# -- the page ------------------------------------------------------------------------------
STYLE = """<style>
.tm{font-size:1rem;line-height:1.45}
.tm h3{margin:1.7rem 0 .15rem;padding:0;font-size:1.35rem}
.tm p{margin:.15rem 0 .7rem}
.tm .hint{opacity:.75;font-size:.92rem}
.tm .banner{border-left:7px solid;border-radius:8px;padding:.8rem 1.1rem;background:rgba(128,128,128,.1)}
.tm .banner b{display:block;font-size:1.35rem}
.tm .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(215px,1fr));gap:.8rem}
.tm .card{border:1px solid rgba(128,128,128,.35);border-radius:10px;padding:.75rem .95rem}
.tm .big{font-size:1.9rem;font-weight:650;line-height:1.2}
.tm .light{display:flex;gap:.4rem;justify-content:space-between;padding:.2rem 0}
.tm .word{font-weight:700;white-space:nowrap}
.tm table{border-collapse:collapse;width:100%;font-size:.95rem}
.tm th,.tm td{text-align:left;padding:.38rem .5rem;border-bottom:1px solid rgba(128,128,128,.3)}
.tm .wide{overflow-x:auto}
.tm ul{list-style:none;margin:0;padding:0}
.tm li{padding:.35rem 0;border-bottom:1px solid rgba(128,128,128,.25)}
.tm img{width:100%;background:#fcfcfb;border-radius:10px;border:1px solid rgba(128,128,128,.35)}
.tm img.map{max-width:900px;display:block}
.tm img.sign{width:24px;height:24px;border:0;background:none;vertical-align:middle}
.tm .key{display:flex;flex-wrap:wrap;gap:.35rem 1.3rem;margin:.7rem 0;font-size:.95rem}
</style>"""


def _card(label, value, note):
    return (f'<div class="card"><div>{label}</div><div class="big">{escape(str(value))}</div>'
            f'<div class="hint">{escape(note)}</div></div>')


def _section(title, hint, body):
    return f'<h3>{escape(title)}</h3><p class="hint">{escape(hint)}</p>{body}'


def _numbers(state):
    s = helpers.traffic_summary(state)
    level, meaning = LEVELS.get(s["density"], ("Unknown", ""))
    moving = max(0, s["vehicle_count"] - s["stopped_count"])
    count = s["accident_count"]
    return ('<div class="grid">'
            + _card("Vehicles on the road", s["vehicle_count"],
                    f"{moving} moving, {s['stopped_count']} standing still")
            + _card("Average speed", f"{s['average_speed_kmh']:.0f} km/h",
                    "Includes vehicles waiting at red lights")
            + _card("Traffic", level, meaning)
            + _card("Accidents in this run", count, "None so far" if not count else "Details below")
            + "</div>")


def _junction_cards(state):
    cards = []
    for snap in state.get("signals") or []:
        if not snap.get("state"):
            continue
        rows = "".join(
            f'<div class="light"><span>{escape(road)}</span><span class="word" '
            f'style="color:{LIGHTS[c][2]}">{LIGHTS[c][0]} {LIGHTS[c][1]}</span></div>'
            for road, c in light_rows(snap))
        cards.append(f'<div class="card"><b>{escape(junction_name(snap.get("intersection")))}</b>'
                     f'{rows}<div class="hint">{escape(light_note(snap))}</div></div>')
    if not cards:
        return "<p>The lights are shown here while the traffic system is running.</p>"
    return f'<div class="grid">{"".join(cards)}</div>'


def _vehicle_table(state):
    vehicles = sorted(state.get("vehicles") or [],
                      key=lambda v: (KIND_ORDER.get(v.get("category"), 9), v.get("actor_id", 0)))
    if not vehicles:
        return "<p>No vehicles at the moment.</p>"
    rows = []
    for v in vehicles:
        kind, type_id, actor_id = v.get("category"), v.get("type_id"), v.get("actor_id", 0)
        rows.append("<tr>" + "".join(f"<td>{cell}</td>" for cell in (
            f"{ICONS.get(kind, ICONS['car'])} {escape(vehicle_name(type_id))}",
            escape(owner_name(actor_id, kind, type_id)), escape(number_plate(actor_id)),
            escape(KIND_WORDS.get(kind, "Vehicle")),
            f"{float(v.get('speed_kmh') or 0):.0f} km/h", escape(doing_now(v)))) + "</tr>")
    head = "".join(f"<th>{h}</th>" for h in ("Vehicle", "Owner (made up)", "Number plate (made up)",
                                             "Kind", "Speed", "What it is doing"))
    return f'<div class="wide"><table><tr>{head}</tr>{"".join(rows)}</table></div>'


def _list(items):
    return "<ul>" + "".join(f"<li>{item}</li>" for item in items) + "</ul>"


def page_html(state, status, history=None, accidents=None, roads=None, proof=None,
              safety_proof=None):
    """The complete simple view. `history` comes from helpers.history_frame()."""
    colour, title, sentence = headline(state or {}, status)
    out = [STYLE, f'<div class="tm"><div class="banner" style="border-color:{colour}">'
                  f"<b>{escape(title)}</b>{escape(sentence)}</div>"]
    if not state:
        return "".join(out) + "</div>"
    history = pd.DataFrame() if history is None else history
    accidents = pd.DataFrame() if accidents is None else accidents
    junctions = state.get("junctions") or {}
    live = status == helpers.LIVE

    out.append(_section("The road in four numbers", "What is happening across the whole town.",
                        _numbers(state)))
    spots = danger_spots(accident_places(accidents))
    picture = map_image(state, roads, spots)
    out.append(_section("Live map" if live else "Map at the end of the last run",
                        map_sentence(state) + " North is at the top.",
                        picture.replace("<img ", '<img class="map" ', 1) + map_key() if picture
                        else "<p>The map appears the next time you run the traffic system.</p>"))
    lines = ambulance_sentences(state)
    guardian = state.get("guardian") or {}
    helping = guardian.get("help", True)
    lines += [guardian_sentence(s, helping) for s in guardian.get("now") or []]
    if live and not helping:
        lines.append("The ambulance help is switched off for this comparison run.")
    out.append(_section("Ambulance Guardian", "A green light is useless if the road is blocked. "
                        "So the system also looks at what stands in the ambulance's way.",
                        "".join(f"<p>&#128657; {escape(t)}</p>" for t in lines) if lines and live
                        else "<p>No ambulance on the road right now.</p>" if live
                        else "<p>Shown here while the traffic system is running.</p>"))
    report = report_sentence(guardian.get("report"))
    if report:
        out.append(f"<p>&#128203; {escape(report)}</p>")
    out.append(_section("Traffic lights", "Which road may drive at each junction. Busier roads "
                        "get a longer green light.", _junction_cards(state)))
    reasons = [f"<b>{clock(d.get('time'))}</b> {escape(decision_sentence(d))}"
               for d in reversed(state.get("decisions") or [])]
    if reasons:
        out.append(_section("Why did the lights change?", "The system explains its own "
                            "decisions. Newest first.", _list(reasons[:6])))
    safety = state.get("safety") or {}
    by_id = {v.get("actor_id"): v for v in state.get("vehicles") or []}
    told = [risk_sentence(r, by_id, safety.get("acting", True)) for r in safety.get("now") or []]
    body = (_list(f"&#9888;&#65039; {escape(t)}" for t in told[:4]) if told and live
            else "<p>No accident is about to happen right now.</p>" if live
            else "<p>Shown here while the traffic system is running.</p>")
    score = safety_sentence(safety.get("score"))
    if score:
        body += f"<p>&#128203; {escape(score)}</p>"
    if spots:
        body += "<p><b>Danger spots</b>, from all saved accidents:</p>" + _list(
            f"{plural(count, 'accident')} {escape(nearest_junction(x, y, junctions) or 'here')}"
            for x, y, count in spots[:4])
    out.append(_section("Accident prevention", "The system works out where every vehicle will be "
                        "in the next seconds and warns a driver before a crash.", body))
    events = []
    for alert in reversed((state.get("alerts") or {}).get("recent") or []):
        told = event_sentence(alert, junctions)
        if told:
            events.append((clock(alert.get("timestamp")), *told))
    out.append(_section("What just happened", "Newest first.",
                        _list(f"<b>{t}</b> {icon} {escape(text)}" for t, icon, text in events[:8])
                        if events else "<p>Nothing special so far.</p>"))
    out.append(_section("Speed during this run", speed_sentence(history) or
                        "A line appears here after a few seconds.", speed_image(history)))
    out.append(_section("Does the ambulance help really work?", "The same starting traffic, "
                        "once with and once without the help.", comparison_html(proof)))
    out.append(_section("Does the accident prevention really work?", "A near miss means only "
                        "emergency braking could still prevent the crash.",
                        comparison_html(safety_proof, "accident_prevention")))
    if not accidents.empty and "detected_at" in accidents.columns:
        rows = accidents.sort_values("detected_at", ascending=False).head(5).to_dict("records")
        out.append(_section("Latest accidents, all runs",
                            f"{plural(len(accidents), 'accident')} saved in total.",
                            _list(f"<b>{escape(day_and_clock(r.get('detected_at')))}</b> &#128165; "
                                  f"{escape(SEVERITY.get(r.get('severity'), 'Accident'))}: "
                                  f"{escape(accident_sentence(r, junctions))}" for r in rows)))
    out.append(_section("Every vehicle", "The vehicles are simulated. Owners and number plates are "
                        "made up so you can tell the vehicles apart.", _vehicle_table(state)))
    return "".join(out) + "</div>"


def read_roads(path):
    """The road points saved by the traffic system, or [] if there are none."""
    try:
        points = json.loads(path.read_text(encoding="utf-8"))
        return [(float(x), float(y)) for x, y in points]
    except (OSError, ValueError, TypeError):
        return []
