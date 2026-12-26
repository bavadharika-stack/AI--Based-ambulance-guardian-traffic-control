"""Offline tests for the plain-language dashboard view.

Run:  py -3.12 -m unittest tests.test_dashboard_friendly -v
"""

import base64
import re
import unittest

import pandas as pd

from dashboard import friendly, helpers
from dashboard.registry import number_plate, owner_name, thing_name, vehicle_name


def vehicle(actor_id=128, type_id="vehicle.ford.ambulance", category="ambulance", **more):
    data = {"actor_id": actor_id, "type_id": type_id, "category": category,
            "speed_kmh": 28.6, "state": "NORMAL", "long_stopped": False, "x": 10.0, "y": 5.0}
    data.update(more)
    return data


def live_state(**more):
    state = {"updated_at": "2026-12-24T15:12:04", "running": True,
             "traffic": {"vehicle_count": 2, "average_speed_kmh": 21.9, "density": "MEDIUM",
                         "stopped_count": 1},
             "vehicles": [vehicle(), vehicle(130, "vehicle.nissan.patrol_2021", "car",
                                             state="STOPPED", speed_kmh=0.0, x=-20.0)],
             "junctions": {"INT-3": [0.0, 0.0]},
             "signals": [{"intersection": "INT-3", "state": "GREEN", "seconds_left": 5.2,
                          "priority_phase": None, "lights": {"9": "Green", "18": "Red"},
                          "phases": [{"name": "axis0", "lights": [9]},
                                     {"name": "axis1", "lights": [18]}]}],
             "ambulances": [{"actor_id": 128, "intersection": "INT-3", "distance_m": 41.6,
                             "trend": "APPROACHING"}],
             "emergency": {"granted": [], "claims": []},
             "alerts": {"accident_count": 0, "recent": []}}
    state.update(more)
    return state


class TestNames(unittest.TestCase):
    def test_vehicle_names_are_readable(self):
        for type_id, name in (("vehicle.nissan.patrol_2021", "Nissan Patrol"),
                              ("vehicle.mitsubishi.fusorosa", "Mitsubishi Rosa Bus"),
                              ("vehicle.dodge.charger_police_2020", "Dodge Police Car"),
                              ("vehicle.audi.a2", "Audi A2"),
                              ("vehicle.brand.new_thing", "Brand New Thing"),
                              (None, "Unknown vehicle")):
            self.assertEqual(vehicle_name(type_id), name)

    def test_things(self):
        self.assertEqual(thing_name("static.pole"), "a pole")
        self.assertEqual(thing_name("static.something"), "an object beside the road")

    def test_owner_is_stable_and_differs_between_neighbours(self):
        self.assertEqual(owner_name(130), owner_name(130))
        self.assertEqual(len({owner_name(i) for i in range(100, 300)}), 200)

    def test_services_own_their_vehicles(self):
        self.assertEqual(owner_name(1, "ambulance"), "City Ambulance Service")
        self.assertEqual(owner_name(1, "truck", "vehicle.carlamotors.firetruck"),
                         "City Fire Service")

    def test_plate_is_obviously_fake(self):
        self.assertEqual(number_plate(7), "DEMO 0007")


class TestSentences(unittest.TestCase):
    def test_lights_come_from_the_real_colours(self):
        self.assertEqual(friendly.light_rows(live_state()["signals"][0]),
                         [("East-West road", "Green"), ("North-South road", "Red")])

    def test_light_notes(self):
        self.assertEqual(friendly.light_note({"state": "GREEN", "seconds_left": 5.2}),
                         "Changes in about 6 s")
        self.assertIn("ambulance", friendly.light_note({"state": "GREEN",
                                                        "priority_phase": "axis0"}))

    def test_ambulance(self):
        state = live_state(emergency={"granted": [{"intersection": "INT-3", "phase": "axis0"}]})
        line = friendly.ambulance_sentences(state)[0]
        self.assertIn("driving towards Junction 3, 42 m away", line)
        self.assertIn("green light", line)

    def test_accident_with_missing_second_id(self):
        row = {"vehicle_1_type": "vehicle.audi.tt", "vehicle_1_id": 5, "vehicle_1_category": "car",
               "vehicle_2_type": "static.pole", "vehicle_2_id": float("nan"),
               "vehicle_2_category": "static_object", "x": 60.0, "y": 0.0}
        self.assertEqual(friendly.accident_sentence(row, {"INT-3": [0.0, 0.0]}),
                         f"Audi TT ({owner_name(5)}) hit a pole, about 60 m from Junction 3.")
        self.assertTrue(friendly.accident_sentence(row).endswith("hit a pole."))

    def test_no_blame_when_two_vehicles_collide(self):
        row = {"vehicle_1_type": "vehicle.audi.tt", "vehicle_1_id": 5, "vehicle_1_category": "car",
               "vehicle_2_type": "vehicle.audi.a2", "vehicle_2_id": 6, "vehicle_2_category": "car"}
        self.assertIn("collided", friendly.accident_sentence(row))

    def test_events(self):
        def text(kind, **details):
            return friendly.event_sentence({"kind": kind, "details": details})
        self.assertIn("Junction 3", text("EMERGENCY_PRIORITY", intersection="INT-3",
                                         event="EMERGENCY_PRIORITY_ACTIVATED")[1])
        self.assertIn("towed", text("VEHICLE_TOWED", type_id="vehicle.audi.a2")[1])
        self.assertIn("blocking Junction 3", text("VEHICLE_TOWED", type_id="vehicle.audi.a2",
                                                  blocked_junction="INT-3")[1])
        self.assertIsNone(text("ACCIDENT_RECORDED"))

    def test_headlines(self):
        self.assertIn("Live", friendly.headline(live_state(), helpers.LIVE)[1])
        self.assertIn("switched off", friendly.headline(live_state(), helpers.STOPPED)[1])
        self.assertIn("No news", friendly.headline(live_state(), helpers.STALE)[1])


def drawing(state, roads=()):
    """The SVG text behind the map picture."""
    return base64.b64decode(re.search(r"base64,([^\"]+)", friendly.map_image(state, roads))[1]).decode()


class TestMap(unittest.TestCase):
    ROAD = [(float(x), 0.0) for x in range(-40, 41, 4)]

    def test_road_points_become_one_smooth_line(self):
        self.assertEqual(friendly.road_lines(self.ROAD), [self.ROAD])
        self.assertEqual(len(friendly.road_lines(self.ROAD + [(0.0, 90.0)])), 2)

    def test_light_colours_are_drawn_only_while_running(self):
        state = live_state()
        state["signals"][0]["stops"] = {"9": [5.0, 0.0, 0], "18": [0.0, 5.0, 90]}
        svg = drawing(state, self.ROAD)
        self.assertIn(friendly.LIGHT_FILL["Green"], svg)
        self.assertIn(friendly.LIGHT_FILL["Red"], svg)
        state["signals"][0]["state"] = None
        self.assertNotIn(friendly.LIGHT_FILL["Green"], drawing(state, self.ROAD))

    def test_vehicle_points_where_it_drives(self):
        state = live_state(vehicles=[vehicle(1, "vehicle.audi.tt", "car", yaw=-90)])
        self.assertIn("rotate(-90)", drawing(state))
        self.assertNotIn("rotate", drawing(live_state()))          # older state file

    def test_names_on_the_map(self):
        svg = drawing(live_state(), self.ROAD)
        self.assertIn(">3</text>", svg)
        self.assertIn("Ambulance", svg)

    def test_only_recent_crashes_are_marked(self):
        def crash(stamp):
            return {"kind": "ACCIDENT", "timestamp": stamp, "details": {"x": 1.0, "y": 2.0}}
        alerts = {"recent": [crash("2026-12-24T15:11:30"), crash("2026-12-24T15:01:00")]}
        self.assertEqual(friendly.recent_crashes(live_state(alerts=alerts)), [(1.0, 2.0)])

    def test_sentence(self):
        cars = [vehicle(i, "vehicle.audi.tt", "car", state="STOPPED") for i in range(4)]
        text = friendly.map_sentence(live_state(vehicles=cars + [vehicle()]))
        self.assertIn("1 vehicle driving and 4 standing still", text)
        self.assertIn("Junction 3, with 4 vehicles", text)


class TestExplanations(unittest.TestCase):
    def test_why_a_road_got_its_green(self):
        base = {"junction": "INT-4", "road": "axis0", "green_s": 20, "ambulance": False,
                "waiting": {"axis0": 6, "axis1": 2}}
        self.assertEqual(friendly.decision_sentence(base),
                         "Junction 4: the East-West road got 20 s because 6 vehicles waited "
                         "there (2 on the other road).")
        nobody = dict(base, green_s=8, waiting={"axis0": 0, "axis1": 2})
        self.assertIn("nobody was waiting", friendly.decision_sentence(nobody))
        self.assertIn("because the ambulance is coming. 2 vehicles",
                      friendly.decision_sentence(dict(base, ambulance=True)))

    def test_guardian(self):
        crash = {"obstacle": "CRASH", "cause_type": "vehicle.audi.a2", "vehicles": 1}
        self.assertIn("crashed Audi A2", friendly.guardian_sentence(crash))
        self.assertNotIn("towed", friendly.guardian_sentence(crash, helping=False))
        self.assertIn("free", friendly.guardian_sentence({"obstacle": "NONE"}))

    def test_report(self):
        text = friendly.report_sentence({"seconds": 300, "metres": 1800, "average_kmh": 21.6,
                                         "stopped_s": 12, "stopped_by": {"QUEUE": 9, "NONE": 3}})
        self.assertIn("1.8 km in 5.0 minutes", text)
        self.assertIn("12 seconds: 9 s behind other vehicles, 3 s for other reasons", text)
        self.assertEqual(friendly.report_sentence({}), "")

    def test_proof_is_never_claimed_without_data(self):
        self.assertIn("Not measured yet", friendly.comparison_html(None))
        sides = {"with": 20.0, "without": 16.0}
        few = {"pairs": 2, "enough": False, "faster_in": 1, "ambulance_kmh": sides,
               "ambulance_stopped_pct": sides, "others_kmh": sides}
        self.assertIn("may be luck", friendly.comparison_html(few))


class TestSafety(unittest.TestCase):
    VEHICLES = {1: {"type_id": "vehicle.audi.tt"}, 2: {"type_id": "vehicle.nissan.micra"}}

    def test_risk_sentences(self):
        risk = {"kind": "BEHIND", "slow_id": 1, "other_id": 2, "seconds": 1.8}
        text = friendly.risk_sentence(risk, self.VEHICLES)
        self.assertIn("The Audi TT is coming up too fast behind the Nissan Micra", text)
        self.assertIn("about 2 s. It was told to slow down", text)
        self.assertIn("Nobody is warned", friendly.risk_sentence(risk, self.VEHICLES, False))
        self.assertIn("cross", friendly.risk_sentence(dict(risk, kind="CROSSING"), self.VEHICLES))

    def test_score(self):
        score = {"warnings": 5, "near_misses": 1, "accidents": 0, "foreseen": 0, "lead_s": None}
        self.assertEqual(friendly.safety_sentence(score),
                         "In this run: 5 warnings and 1 near miss. No two vehicles hit each other.")
        text = friendly.safety_sentence(dict(score, near_misses=2, accidents=3, foreseen=2,
                                             lead_s=1.44))
        self.assertIn("2 near misses. 3 accidents between vehicles, 2 of them seen coming, "
                      "on average 1.4 s before.", text)

    def test_danger_spots_and_warned_vehicle_on_the_page(self):
        accidents = pd.DataFrame({"x": [0, 2, 4], "y": [0, 1, 0], "detected_at": ["2026-12-24"] * 3})
        state = live_state(safety={"acting": True, "warned": [130], "score": {}, "now": []})
        page = friendly.page_html(state, helpers.LIVE, accidents=accidents)
        self.assertIn("3 accidents at Junction 3", page)
        self.assertIn("No accident is about to happen", page)
        self.assertIn("#e8590c", drawing(state))


class TestPage(unittest.TestCase):
    def test_page_has_no_simulator_jargon(self):
        page = friendly.page_html(live_state(), helpers.LIVE, roads=[(0, 0), (4, 0)])
        for word in ("vehicle.", "INT-", "axis", "STOPPED", "MEDIUM"):
            self.assertNotIn(word, page)
        for word in ("Nissan Patrol", "Junction 3", "GO", "STOP", "made up", "<img"):
            self.assertIn(word, page)

    def test_text_from_the_data_is_escaped(self):
        state = live_state(vehicles=[vehicle(1, "vehicle.x.<script>", "car")])
        self.assertNotIn("<script>", friendly.page_html(state, helpers.LIVE).lower())

    def test_old_state_file_without_positions_still_works(self):
        old = vehicle()
        del old["x"], old["y"]
        state = live_state(vehicles=[old], signals=[{"intersection": "INT-1", "state": None}])
        del state["junctions"]
        page = friendly.page_html(state, helpers.STOPPED)
        self.assertIn("The map appears the next time", page)

    def test_no_state(self):
        self.assertIn("Nothing to show yet", friendly.page_html(None, helpers.NO_DATA))

    def test_speed_sentence_and_picture(self):
        times = pd.date_range("2026-12-24 15:00", periods=9, freq="2s")
        history = pd.DataFrame({"avg_speed_kmh": [10.0] * 3 + [15.0] * 3 + [20.0] * 3}, index=times)
        self.assertIn("got faster", friendly.speed_sentence(history))
        self.assertIn("<img", friendly.speed_image(history))
        self.assertEqual(friendly.speed_image(history.head(1)), "")


if __name__ == "__main__":
    unittest.main()
