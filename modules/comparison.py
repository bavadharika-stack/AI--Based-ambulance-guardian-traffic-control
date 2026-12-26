"""Do the ambulance help and the accident prevention really work?

run_comparison.py starts the same traffic twice per seed: once with one of these
features and once without it. Every finished run adds one row to data/run_summary.csv.
Here those rows are paired by seed, so like is compared with like. No CARLA.
"""

import csv
from pathlib import Path

import config

FIELDS = ["batch", "seed", "finished_at", "ambulance_help", "signal_control", "vehicles",
          "seconds", "ambulance_kmh", "ambulance_stopped_pct", "ambulance_metres",
          "junctions_passed", "others_kmh", "others_stopped_pct", "accidents", "towed",
          "stage_errors", "accident_prevention", "warnings", "near_misses",
          "accidents_foreseen"]
AMBULANCE, ACCIDENTS = "ambulance_help", "accident_prevention"      # what can be tested
MIN_PAIRS = 3           # with fewer pairs a difference may be pure luck


def append_summary(row, path=None):
    target = Path(config.RUN_SUMMARY_FILE if path is None else path)
    target.parent.mkdir(parents=True, exist_ok=True)
    fresh = not target.exists() or target.stat().st_size == 0
    if not fresh:
        with target.open(newline="", encoding="utf-8") as handle:
            old = csv.DictReader(handle)
            if old.fieldnames != FIELDS:             # written by an older version: add columns
                rows = [{name: r.get(name) or "" for name in FIELDS} for r in old]
                fresh = None
        if fresh is None:
            with target.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=FIELDS)
                writer.writeheader()
                writer.writerows(rows)
    with target.open("a", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        if fresh:
            writer.writeheader()
        writer.writerow(row)


def read_summaries(path=None):
    target = Path(config.RUN_SUMMARY_FILE if path is None else path)
    try:
        with target.open(newline="", encoding="utf-8") as handle:
            return list(csv.DictReader(handle))
    except OSError:
        return []


def latest_batch(rows, factor=AMBULANCE):
    """The newest batch that switched `factor` off in some of its runs."""
    named = [r["batch"] for r in rows if r.get("batch") and r.get(factor) == "no"]
    return named[-1] if named else None


def is_valid(row):
    """False for a run in which the traffic never drove (a failed start of CARLA).

    Judged only by the OTHER vehicles, never by how the ambulance did, so a bad
    result can not be removed this way.
    """
    return float(row.get("others_kmh") or 0) >= 1.0


def missing_runs(rows, batch, factor=AMBULANCE):
    """[(seed, "yes"/"no")] of a batch that failed or never ran."""
    mine = [r for r in rows if r.get("batch") == batch]
    done = {(r["seed"], r[factor]) for r in mine if is_valid(r)}
    return [(seed, side) for seed in sorted({r["seed"] for r in mine}, key=int)
            for side in ("yes", "no") if (seed, side) not in done]


def compare(rows, batch=None, factor=AMBULANCE):
    """Averages over the complete pairs of one batch, or None if there are none."""
    batch = batch or latest_batch(rows, factor)
    pairs, failed = {}, 0
    for row in rows:
        if batch and row.get("batch") == batch:
            if not is_valid(row):
                failed += 1
                continue
            pairs.setdefault(row["seed"], {})[row[factor]] = row
    complete = [p for p in pairs.values() if "yes" in p and "no" in p]
    if not complete:
        return None

    def mean(side, column):
        return sum(float(p[side].get(column) or 0) for p in complete) / len(complete)

    result = {"factor": factor, "batch": batch, "pairs": len(complete),
              "enough": len(complete) >= MIN_PAIRS, "failed": failed,
              "to_repeat": len(missing_runs(rows, batch, factor))}
    for column in ("ambulance_kmh", "ambulance_stopped_pct", "others_kmh",
                   "others_stopped_pct", "accidents", "near_misses"):
        result[column] = {"with": round(mean("yes", column), 1),
                          "without": round(mean("no", column), 1)}
    result["faster_in"] = sum(float(p["yes"]["ambulance_kmh"]) > float(p["no"]["ambulance_kmh"])
                              for p in complete)
    result["safer_in"] = sum(float(p["yes"].get("near_misses") or 0)
                             < float(p["no"].get("near_misses") or 0) for p in complete)
    without = result["ambulance_kmh"]["without"]
    result["speed_gain_pct"] = (round((result["ambulance_kmh"]["with"] / without - 1) * 100)
                                if without else None)
    return result


def text_report(result):
    if result is None:
        return "No complete pair of runs yet."
    lines = [f"{result['pairs']} pairs of runs (batch {result['batch']})", "",
             f"{'':34}{'with help':>12}{'without':>12}"]
    for column, label in (("ambulance_kmh", "Ambulance average speed (km/h)"),
                          ("ambulance_stopped_pct", "Ambulance standing still (%)"),
                          ("others_kmh", "Other vehicles, speed (km/h)"),
                          ("others_stopped_pct", "Other vehicles standing still (%)"),
                          ("near_misses", "Near misses per run"),
                          ("accidents", "Accidents per run")):
        lines.append(f"{label:34}{result[column]['with']:>12}{result[column]['without']:>12}")
    if result["factor"] == ACCIDENTS:
        lines += ["", f"There were fewer near misses with help in {result['safer_in']} of "
                      f"{result['pairs']} pairs."]
    else:
        lines += ["", f"The ambulance was faster with help in {result['faster_in']} of "
                      f"{result['pairs']} pairs."]
    if not result["enough"]:
        lines.append(f"Fewer than {MIN_PAIRS} pairs: this may still be luck.")
    if result["failed"]:
        lines.append(f"{result['failed']} failed run(s) left out: no vehicle was driving at all.")
    if result["to_repeat"]:
        lines.append(f"{result['to_repeat']} run(s) still have to be repeated (--repair).")
    return "\n".join(lines)
