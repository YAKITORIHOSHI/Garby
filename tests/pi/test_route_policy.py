"""Which route may start from where GARBY is (owner, 2026-11-19 evening).

"The app does not know where garby is; if garby was on the disposal/collection area, the
return to base was not available yet the status says that garby was at collection area."
Floor log 2026-11-19 (artifacts/janitor-run-2026-11-19): 18:25:39 OUTBOUND COMPLETE, 18:26:02
the phone's emergency stop turned the executor IDLE and the shutdown/power-on that followed
left it IDLE, while route-place.json still said POINT_B; the app offered only "Go". At 16:46
"Go" was pressed with GARBY at the hallway end after a route fault: it drove into a wall.
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import queue
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import route_policy
from route_place import RoutePlace
from test_runtime import load_runtime


def offer(place, state="IDLE", **kwargs):
    options = dict(connected=True, stopped=False, busy=False)
    options.update(kwargs)
    return route_policy.route_offer(place, state, **options)


class RouteOfferTests(unittest.TestCase):
    def test_go_only_from_the_base(self):
        self.assertTrue(offer("POINT_A").can_go)
        for place in ("POINT_B", "IN_TRANSIT", "UNKNOWN", "elsewhere"):
            with self.subTest(place=place):
                result = offer(place)
                self.assertFalse(result.can_go)
                self.assertTrue(result.go_blocked)
        self.assertIn("Return to Base", offer("POINT_B").go_blocked)

    def test_return_from_the_collection_area_idle_or_parked(self):
        idle = offer("POINT_B")
        self.assertTrue(idle.can_return)
        self.assertEqual(idle.return_suffix, ":B")
        parked = offer("POINT_B", "AT_DESTINATION")
        self.assertTrue(parked.can_return)
        self.assertEqual(parked.return_suffix, "")
        # The executor's own OUTBOUND COMPLETE stands even if the record says otherwise.
        self.assertEqual(offer("IN_TRANSIT", "AT_DESTINATION").return_suffix, "")
        self.assertFalse(offer("POINT_B", "AT_DESTINATION").can_go)

    def test_no_return_from_the_base_on_the_way_or_unknown(self):
        self.assertIn("already at the Base", offer("POINT_A").return_blocked)
        for place in ("POINT_A", "IN_TRANSIT", "UNKNOWN"):
            with self.subTest(place=place):
                result = offer(place)
                self.assertFalse(result.can_return)
                self.assertIsNone(result.return_suffix)

    def test_link_stop_pending_and_moving_block_both(self):
        for kwargs, state, text in (({"connected": False}, "IDLE", "not connected"),
                                    ({"stopped": True}, "IDLE", "emergency stop"),
                                    ({"busy": True}, "IDLE", "still being confirmed"),
                                    ({}, "OUTBOUND", "driving to the Collection area"),
                                    ({}, "RETURNING", "returning"),
                                    ({}, "FAULT", "route fault"),
                                    ({}, "UNKNOWN", "Waiting for GARBY")):
            with self.subTest(state=state, kwargs=kwargs):
                for place in ("POINT_A", "POINT_B"):
                    result = offer(place, state, **kwargs)
                    self.assertFalse(result.can_go)
                    self.assertFalse(result.can_return)
                    self.assertIn(text, result.go_blocked + result.return_blocked)

    def test_the_developer_may_set_the_place_unless_a_route_moves(self):
        for state in ("IDLE", "AT_DESTINATION", "FAULT", "UNKNOWN"):
            self.assertTrue(offer("IN_TRANSIT", state, stopped=True, connected=False).can_set_place)
        for state in ("OUTBOUND", "RETURNING", "REVERSING", "TESTING"):
            with self.subTest(state=state):
                result = offer("POINT_A", state)
                self.assertFalse(result.can_set_place)
                self.assertIn("when it has stopped", result.set_place_blocked)

    def test_the_route_test_does_not_check_the_place(self):
        self.assertTrue(offer("POINT_B", place_check=False).can_go)
        self.assertEqual(offer("POINT_A", place_check=False).return_suffix, ":B")
        # Everything else still applies.
        self.assertFalse(offer("POINT_B", "OUTBOUND", place_check=False).can_go)
        self.assertFalse(offer("POINT_A", stopped=True, place_check=False).can_return)

    def test_the_mirror_object(self):
        document = offer("POINT_B").mirror(place_source="OUTBOUND_COMPLETE", place_at=1234)
        self.assertEqual(document, {
            "place": "POINT_B", "placeName": "Collection area", "placeSource": "OUTBOUND_COMPLETE",
            "placeAt": 1234, "canGo": False, "goBlocked": document["goBlocked"],
            "canReturn": True, "returnBlocked": "", "canSetPlace": True, "setPlaceBlocked": ""})
        self.assertTrue(document["goBlocked"])
        self.assertEqual(offer("UNKNOWN").mirror(place_at=-5)["placeAt"], 0)


class OperatorPlaceTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.path = Path(self.directory.name) / "place.json"
        self.place = RoutePlace(self.path, clock=lambda: 2000.0)

    def tearDown(self):
        self.directory.cleanup()

    def test_set_by_hand_is_saved_with_its_source(self):
        self.place.on_state("AT_DESTINATION")
        self.assertTrue(self.place.set_by_operator("POINT_A"))
        reloaded = RoutePlace(self.path)
        point, at, arrival = reloaded.snapshot()
        self.assertEqual((point, at, reloaded.source()), ("POINT_A", 2000000, "OPERATOR"))
        self.assertEqual(arrival, {"point": "POINT_A", "name": "Base", "confirmedAt": 2000000,
                                   "source": "OPERATOR"})

    def test_the_same_place_is_taken_and_anything_else_refused(self):
        self.place.set_by_operator("POINT_B")
        self.assertTrue(self.place.set_by_operator("POINT_B"))
        for point in ("IN_TRANSIT", "UNKNOWN", "elsewhere"):
            self.assertFalse(self.place.set_by_operator(point))
        self.assertEqual(self.place.point, "POINT_B")


class RuntimeRouteTests(unittest.TestCase):
    """The Pi's own gates: the manual start, the phone's disposal relay, the return relay."""

    def setUp(self):
        self.runtime = load_runtime()
        self.runtime.ble_connected.set()
        self.runtime.publish_robot_state("IDLE")

    def tearDown(self):
        self.runtime.ble_connected.clear()
        self.runtime.publish_robot_state("UNKNOWN")

    def test_the_manual_start_is_refused_at_the_collection_area(self):
        self.runtime.place_record.set_by_operator("POINT_B")
        result = self.runtime.request_manual_start()
        self.assertFalse(result["pending"])
        self.assertIn("Return to Base", result["message"])
        self.assertFalse(self.runtime.manual_disposal_available())
        self.assertEqual(self.runtime.disposal_unavailable_reason(), "at_collection_area")

    def test_the_mirror_carries_the_route_object(self):
        self.runtime.place_record.set_by_operator("POINT_B")
        route = self.runtime.build_operator_mirror()["route"]
        self.assertEqual((route["place"], route["canReturn"], route["canGo"]),
                         ("POINT_B", True, False))
        self.assertEqual(route["placeSource"], "OPERATOR")

    def return_loop(self, state, place, polls=2):
        """Run the reset loop on one fresh pending request; (sent packets, outcomes)."""
        runtime = self.runtime
        runtime.publish_robot_state(state)
        if place:
            runtime.place_record.set_by_operator(place)
        now = [1000.0]
        requested = int(now[0] * 1000)
        command = {"requestedAt": requested, "status": "pending"}
        sent, outcomes = [], []

        class Firebase:
            def __getattr__(self, name):  # status writes the loop does not check
                return lambda *args, **kwargs: True
            def get_reset_command(self, device): return dict(command)
            def mark_reset_ack(self, device, request): command["status"] = "ack"; return True
            def mark_reset_done(self, device, request): outcomes.append(("done", request)); return True
            def mark_reset_failed(self, device, request, reason):
                outcomes.append((reason, request)); command["status"] = "failed"; return True

        class Stop:
            count = 0
            def is_set(self): return self.count >= polls
            def wait(self, delay):
                self.count += 1
                now[0] += 4
                while True:
                    try:
                        sent.append(runtime.ble_send_queue.get_nowait())
                    except queue.Empty:
                        break

        runtime.firebase = Firebase()
        with patch.object(runtime.time, "time", side_effect=lambda: now[0]), \
                patch.object(runtime.time, "monotonic", side_effect=lambda: now[0]):
            runtime.firebase_reset_command_loop(Stop())
        return [packet for packet in sent if packet.startswith("[RESET")], outcomes, requested

    def test_idle_at_the_collection_area_sends_the_parked_return(self):
        sent, outcomes, requested = self.return_loop("IDLE", "POINT_B")
        self.assertEqual(outcomes, [])
        self.assertTrue(sent)
        self.assertTrue(all(packet == f"[RESET:{requested}:B]" for packet in sent))

    def test_over_outbound_complete_the_plain_return_is_sent(self):
        sent, outcomes, requested = self.return_loop("AT_DESTINATION", None)
        self.assertEqual(outcomes, [])
        self.assertTrue(all(packet == f"[RESET:{requested}]" for packet in sent))

    def test_a_return_from_the_base_or_while_driving_is_refused_on_the_pi(self):
        for state, place, reason in (("IDLE", "POINT_A", "already_at_base"),
                                     ("OUTBOUND", None, "robot_not_ready")):
            with self.subTest(state=state):
                sent, outcomes, requested = self.return_loop(state, place)
                self.assertEqual(sent, [])
                self.assertEqual(outcomes, [(reason, requested)])

    def test_the_developer_place_and_route_test_actions(self):
        runtime = self.runtime
        taken, why = runtime.cloud_developer_action("DEV_PLACE_COLLECTION")
        self.assertEqual((taken, why), (True, ""))
        self.assertEqual(runtime.place_record.point, "POINT_B")
        runtime.publish_robot_state("OUTBOUND")
        taken, why = runtime.cloud_developer_action("DEV_PLACE_BASE")
        self.assertFalse(taken)
        self.assertIn("when it has stopped", why)
        runtime.publish_robot_state("IDLE")
        with patch.object(runtime.threading, "Timer",
                          side_effect=lambda delay, fn: types.SimpleNamespace(start=fn)):
            taken, why = runtime.cloud_developer_action("DEV_ROUTE_TO_BASE")
        self.assertEqual((taken, why), (True, ""))
        packets = []
        while True:
            try:
                packets.append(runtime.ble_send_queue.get_nowait())
            except queue.Empty:
                break
        # The repeat a second later is the same packet (the mailbox may merge the two here).
        resets = [packet for packet in packets if packet.startswith("[RESET:")]
        self.assertTrue(resets)
        self.assertTrue(all(packet == resets[0] and packet.endswith(":B]") for packet in resets))
        self.assertEqual(runtime.place_record.point, "POINT_B")
        # The executor's answer to the test is in the log (and the phone's Logs tab): a refused
        # test must not look like a test that is still starting. A repeat is not logged twice.
        request_id = resets[0][len("[RESET:"):-len(":B]")]
        with self.assertLogs("combined_app", level="INFO") as logs:
            runtime.ble_notify_handler(f"[RESET FAILED:{request_id}]")
            runtime.ble_notify_handler(f"[RESET FAILED:{request_id}]")
        tested = [line for line in logs.output if "Route test Collection area -> Base" in line]
        self.assertEqual(len(tested), 1)
        self.assertIn("refused", tested[0])

    def test_the_route_test_to_the_collection_area_sets_the_base_first(self):
        runtime = self.runtime
        runtime.place_record.set_by_operator("POINT_B")
        with patch.object(runtime, "request_manual_start",
                          return_value={"pending": True}) as start:
            taken, why = runtime.cloud_developer_action("DEV_ROUTE_TO_COLLECTION")
        self.assertEqual((taken, why), (True, ""))
        start.assert_called_once_with(place_check=False)
        self.assertEqual(runtime.place_record.point, "POINT_A")

    def test_the_route_tests_need_the_stop_released(self):
        runtime = self.runtime
        with patch.object(runtime.operator_control, "blocks_motion", return_value=True):
            for action in ("DEV_ROUTE_TO_BASE", "DEV_ROUTE_TO_COLLECTION"):
                taken, why = runtime.cloud_developer_action(action)
                self.assertFalse(taken)
                self.assertIn("emergency stop", why)


if __name__ == "__main__":
    unittest.main()
