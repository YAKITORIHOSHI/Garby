"""Last confirmed parking place survives Pi restarts, without granting motion."""
import raspi_path  # noqa: F401
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from route_place import RoutePlace
from test_runtime import load_runtime


class RoutePlaceTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "place.json"
        self.now = 1000.0
        self.place = RoutePlace(self.path, clock=lambda: self.now)

    def test_arrival_survives_shutdown_idle_stop_disconnect_fault_and_tests(self):
        for point in ("POINT_A", "POINT_B"):
            with self.subTest(point=point):
                self.place.on_state("OUTBOUND")
                if point == "POINT_A":
                    self.place.on_return_complete()
                else:
                    self.place.on_state("AT_DESTINATION")
                before = self.place.snapshot()
                restarted = RoutePlace(self.path)
                for state in ("UNKNOWN", "IDLE", "ROUTE_FAULT", "TESTING", "EMERGENCY_STOP"):
                    restarted.on_state(state)
                    self.assertEqual(restarted.snapshot(), before)

    def test_starting_route_persists_in_transit_and_keeps_last_arrival(self):
        self.place.on_return_complete()
        self.now += 10
        self.place.on_state("OUTBOUND")
        point, at, arrival = RoutePlace(self.path).snapshot()
        self.assertEqual((point, at), ("IN_TRANSIT", 1010000))
        self.assertEqual(arrival["point"], "POINT_A")

    def test_a_bin_brought_back_waits_to_be_emptied_across_restarts(self):
        self.assertFalse(self.place.bin_to_empty)
        for back in (self.place.on_return_complete, self.reversed_outbound):
            self.place.on_state("RETURNING")
            self.assertFalse(self.place.bin_to_empty)
            back()
            self.assertTrue(RoutePlace(self.path).bin_to_empty)
            self.place.on_bin_emptied()
            self.assertFalse(RoutePlace(self.path).bin_to_empty)
            back()  # the executor repeats its completion line after every reconnect
            self.assertFalse(RoutePlace(self.path).bin_to_empty)

    def reversed_outbound(self):
        self.place.note_leg("O", True)
        self.place.on_reverse_complete()

    def test_a_record_saved_before_this_rule_counts_a_return_as_not_emptied(self):
        self.path.write_text('{"point": "POINT_A", "source": "RETURN_COMPLETE", "at": 5}')
        self.assertTrue(RoutePlace(self.path).bin_to_empty)
        self.path.write_text('{"point": "POINT_A", "source": "OPERATOR", "at": 5}')
        self.assertFalse(RoutePlace(self.path).bin_to_empty)

    def test_duplicate_arrival_keeps_original_time(self):
        self.place.on_return_complete()
        self.now += 50
        self.place.on_return_complete()
        self.assertEqual(self.place.snapshot()[2]["confirmedAt"], 1000000)

    def test_database_is_adopted_only_before_local_route_evidence(self):
        arrival = {"point": "POINT_B", "confirmedAt": 100, "source": "OUTBOUND_COMPLETE"}
        self.assertTrue(self.place.adopt("POINT_B", arrival, changed_at_ms=100))
        self.assertEqual(RoutePlace(self.path).snapshot(), ("POINT_B", 100, {
            **arrival, "name": "Collection area"}))
        self.place.on_state("RETURNING")
        self.assertFalse(self.place.adopt("POINT_B", arrival))
        self.assertEqual(self.place.point, "IN_TRANSIT")

    def test_bad_saved_record_does_not_invent_a_place(self):
        for content in ("broken", "[]", '{"point":"elsewhere"}'):
            self.path.write_text(content)
            with self.assertLogs("route_place", level="WARNING"):
                self.assertEqual(RoutePlace(self.path).point, "UNKNOWN")

    def test_atomic_save_cannot_finish_older_evidence_after_newer_evidence(self):
        # Delay the arrival's disk write while a route-start callback races it.
        # The latest evidence must win both in memory and after a Pi restart.
        original = self.place._save
        arrival_saving = threading.Event()
        move_saved = threading.Event()
        errors = []
        def save(record):
            if record["point"] == "POINT_A":
                arrival_saving.set()
                move_saved.wait(0.2)
            original(record)
        def arrival():
            try:
                self.place.on_return_complete()
            except Exception as exc:
                errors.append(exc)
        def move():
            try:
                self.place.on_state("OUTBOUND")
            except Exception as exc:
                errors.append(exc)
            finally:
                move_saved.set()
        with patch.object(self.place, "_save", side_effect=save):
            first = threading.Thread(target=arrival)
            second = threading.Thread(target=move)
            first.start()
            self.assertTrue(arrival_saving.wait(2))
            second.start()
            first.join(2)
            second.join(2)
        self.assertFalse(first.is_alive() or second.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(self.place.point, "IN_TRANSIT")
        self.assertEqual(json.loads(self.path.read_text())["point"], "IN_TRANSIT")

    def test_repeated_arrival_retries_a_failed_disk_save_without_changing_its_time(self):
        self.place.on_return_complete()
        self.now += 10
        with patch("route_place.os.replace", side_effect=OSError("busy")), \
                self.assertLogs("route_place", level="WARNING"):
            self.place.on_state("AT_DESTINATION")
        self.assertEqual(RoutePlace(self.path).point, "POINT_A")
        self.now += 10
        self.place.on_state("AT_DESTINATION")
        self.assertEqual(RoutePlace(self.path).snapshot(), self.place.snapshot())
        self.assertEqual(self.place.snapshot()[2]["confirmedAt"], 1010000)


class RuntimePlaceTests(unittest.TestCase):
    def setUp(self):
        self.runtime = load_runtime()

    def test_reverse_completion_reaches_the_place_consumer_for_each_route(self):
        for route, point in (("O", "POINT_A"), ("R", "POINT_B")):
            with self.subTest(route=route):
                self.runtime.ble_notify_handler("[REVERSING]")
                self.runtime.ble_notify_handler(f"[LEG:{route}B:0/7:S:1]")
                self.runtime.ble_notify_handler("[LEG:0]")
                self.runtime.ble_notify_handler("[REVERSE COMPLETE]")
                self.runtime.ble_notify_handler("[IDLE]")
                self.assertEqual(self.runtime.place_record.point, point)

    def test_stale_reverse_completion_after_a_stop_or_disconnect_cannot_invent_arrival(self):
        for state in ("UNKNOWN", "IDLE", "ROUTE_FAULT", "TESTING"):
            with self.subTest(state=state):
                self.runtime.publish_robot_state("REVERSING")
                self.runtime.ble_notify_handler("[LEG:OB:0/7:S:1]")
                self.runtime.publish_robot_state(state)
                self.runtime.ble_notify_handler("[REVERSE COMPLETE]")
                self.assertEqual(self.runtime.place_record.point, "IN_TRANSIT")

    def test_completion_without_reverse_route_cannot_invent_arrival(self):
        self.runtime.ble_notify_handler("[REVERSING]")
        self.runtime.ble_notify_handler("[REVERSE COMPLETE]")
        self.assertEqual(self.runtime.place_record.point, "IN_TRANSIT")

    def test_database_read_failure_does_not_publish_unknown_over_saved_place(self):
        manager = self.runtime.FirebaseManager.__new__(self.runtime.FirebaseManager)
        self.assertEqual(manager._route_location_fields(), {})


if __name__ == "__main__":
    unittest.main()
