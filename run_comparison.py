"""Proves (or disproves) that the ambulance help or the accident prevention works.

Runs the same traffic twice per seed, with and without the feature, and prints the
averages. CARLA must be open. The result also appears on the dashboard.

    py -3.12 run_comparison.py                 5 pairs of 3 minutes
    py -3.12 run_comparison.py --test accidents --pairs 10
    py -3.12 run_comparison.py --repair        repeat only the failed runs of the last test
"""

import argparse
import subprocess
import sys
from datetime import datetime

import config
from modules.comparison import (ACCIDENTS, AMBULANCE, compare, latest_batch, missing_runs,
                                read_summaries, text_report)


TESTS = {"ambulance": ("--no-ambulance-help", AMBULANCE),
         "accidents": ("--no-accident-prevention", ACCIDENTS)}


ATTEMPTS = 3            # a run that fails to start is tried again


def commands(batch, pairs, vehicles, duration, first_seed=1, switch="--no-ambulance-help"):
    """[(label, command)] - the order alternates so neither side always goes first."""
    result = []
    for index in range(pairs):
        seed = first_seed + index
        base = [sys.executable, str(config.BASE_DIR / "main.py"), "--steady-time",
                "--vehicles", str(vehicles), "--ambulances", "1",
                "--duration", str(duration), "--seed", str(seed), "--batch", batch]
        both = [(f"traffic {seed}, with help", base),
                (f"traffic {seed}, without help", base + [switch])]
        result += both if index % 2 == 0 else both[::-1]
    return result


def repair_plan(rows, vehicles, duration):
    """(batch, factor, commands) for the failed runs of the newest test, or None."""
    newest = {latest_batch(rows, factor): (switch, factor) for switch, factor in TESTS.values()}
    newest.pop(None, None)
    if not newest:
        return None
    batch = max(newest)                                  # batches are named by date and time
    switch, factor = newest[batch]
    plan = []
    for seed, side in missing_runs(rows, batch, factor):
        both = commands(batch, 1, vehicles, duration, int(seed), switch)
        plan += [item for item in both if (switch in item[1]) == (side == "no")]
    return batch, factor, plan


def main(argv=None, run=subprocess.run):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--test", choices=sorted(TESTS), default="ambulance")
    parser.add_argument("--pairs", type=int, default=5)
    parser.add_argument("--vehicles", type=int, default=30)
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--repair", action="store_true",
                        help="repeat only the failed or missing runs of the last test")
    args = parser.parse_args(argv)
    batch = f"{datetime.now():%Y%m%d-%H%M%S}"
    switch, factor = TESTS[args.test]
    plan = commands(batch, args.pairs, args.vehicles, args.duration, switch=switch)
    if args.repair:
        repair = repair_plan(read_summaries(), args.vehicles, args.duration)
        if repair is None:
            print("There is no test to repair yet.")
            return 1
        batch, factor, plan = repair
        print(f"{len(plan)} run(s) to repeat." if plan else "Nothing to repeat.")
    try:
        for number, (label, command) in enumerate(plan, start=1):
            print(f"\n=== Run {number} of {len(plan)}: {label} ===", flush=True)
            for attempt in range(ATTEMPTS):
                if attempt:
                    print("That did not work, trying again ...", flush=True)
                failed = run(command, cwd=config.BASE_DIR).returncode != 0
                if not failed:
                    break
            if failed:
                print("This run failed, so the comparison stops here. Is CARLA open?")
                break
    except KeyboardInterrupt:
        print("Stopped. Finished pairs are kept.")
    result = compare(read_summaries(), batch, factor)
    print("\n" + text_report(result))
    return 0 if result else 1


if __name__ == "__main__":
    sys.exit(main())
