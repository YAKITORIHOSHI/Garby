"""Bin thresholds on the Pi (owner, 2026-11-25): "I don't hear a buzzer sound when a certain
threshold of load cell, gas, or bin level has reached" and "it should bypass release stop and
all and run all by itself".

The Pi confirms bin level and gas and must always send them (the executor's buzzer alarm does
not depend on a run being allowed), offer a run only where one may start, and say in plain
words which threshold was reached and why nothing starts.
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
import logging
from pathlib import Path
import re
import tempfile
import threading
import types
import unittest
from unittest.mock import patch

from bin_alerts import BinAlerts, LOAD_TEXT, SCALE_COUNTS_PER_KG, SCALE_ZEROS_KEPT, ScaleZeros, WAIT_TEXT
from bridge_core import BIN_CLEAR_CM, BIN_FULL_CM, SensorLineMonitor, SensorTransitionTracker
import cloud_control as cc
import part_status
from test_runtime import load_runtime

LABELS = {"ULTRASONIC": "ultrasonic", "MQ4": "mq4", "MQ137": "mq137", "MQ135": "mq135"}


class BinLevelTests(unittest.TestCase):
    # What the phone was sent on 2026-12-31 from 2:43 to 2:49, one of several echoes every five
    # seconds, with the bin out (owner: "why everytime it keeps vanishing and not stable").
    RECORDED = (71, 67, 131, 77, 130, 122, 144, 68, 66, 67, 137, 131, 132, 130, 67, 123, 68, 72, 65, 95, 103, 74,
                66, 60, 103, 77, 75, 61, 71, 67, 68, 74, 73, 70, 67, 72, 66, 70, 67, 90, 89, 75, 70, 63, 76, 73,
                90, 72, 92, 68, 97, 103, 69, 67, 124, 68, 124, 71, 122, 132, 70, 130, 90, 132)

    def setUp(self):
        self.tracker = SensorTransitionTracker(stale_after_s=8.0)

    def feed(self, values, start, step=1.0):
        now = start
        for value in values:
            self.tracker.ingest("ultrasonic", value, now)
            now += step
        return now - step

    def qualified(self, at):
        return self.tracker.disposal_evidence(at).bin_qualified

    def test_the_level_holds_still_while_single_echoes_jump(self):
        levels = []
        for at, echo in enumerate(self.RECORDED):
            self.tracker.ingest("ultrasonic", echo, 100 + at)
            levels.append(self.tracker.latest_for_transport("ultrasonic", 100 + at))
        self.assertEqual(levels[:2], [None, None])                 # two echoes are not three
        self.assertTrue(all(65 <= level <= 75 for level in levels[2:]), levels)
        self.assertLessEqual(sum(a != b for a, b in zip(levels[2:], levels[3:])), 6, levels)

    def test_full_starts_and_ends_with_the_level_not_with_an_echo(self):
        at = self.feed((95,) * 15 + (38,) * 7, 100)
        self.assertEqual(self.tracker.bin_level(at), 95.0)        # most of the last 15 s is still far
        at = self.feed((38, 38), at + 1)
        self.assertEqual(self.tracker.bin_level(at), 38.0)
        at = self.feed((43, 76, 42) * 10, at + 1)                 # between the two limits, second bounces
        self.assertEqual(self.tracker.bin_level(at), 38.0)
        at = self.feed((93, 92, 93) * 4, at + 1)                  # emptied
        self.assertAlmostEqual(self.tracker.bin_level(at), 93.0, delta=1)
        self.assertGreater(BIN_CLEAR_CM, BIN_FULL_CM)

    def test_an_echo_from_below_the_floor_counts_only_when_nothing_nearer_answers(self):
        at = self.feed((131, 68, 131, 68, 131, 131, 68), 100)
        self.assertEqual(self.tracker.bin_level(at), 68.0)
        at = self.feed((131,) * 40, at + 1)                       # the bin is not there
        self.assertEqual(self.tracker.bin_level(at), 131.0)

    def test_trash_against_the_sensor_gives_no_echo_and_still_counts_as_full(self):
        at = self.feed((30, 20, 10), 100)
        self.assertEqual(self.tracker.bin_level(at), 20.0)
        at = self.feed((999,) * 300, 103)
        self.assertEqual(self.tracker.bin_level(at), 20.0)
        self.assertEqual(self.tracker.latest_for_transport("ultrasonic", at), 20.0)   # the phone too
        at = self.feed((80, 80, 80), at + 1)                      # emptied
        self.assertEqual(self.tracker.bin_level(at), 80.0)

    def test_no_echo_alone_is_never_full_and_does_not_hold_for_ever(self):
        at = self.feed((999,) * 20, 100)
        self.assertIsNone(self.tracker.bin_level(at))
        at = self.feed((80, 80, 80, 999, 999), 130)
        self.assertEqual(self.tracker.bin_level(at), 80.0)
        at = self.feed((30, 30, 30), 140)
        self.assertEqual(self.tracker.bin_level(at), 30.0)
        at = self.feed((999,) * 700, 143)
        self.assertIsNone(self.tracker.bin_level(at))

    def test_a_missed_or_broken_reading_does_not_take_the_level_away(self):
        self.tracker.collect_due(99)
        at = self.feed((95,) * 10 + (-1, 999, 0, 700, -1), 100)   # a single -1 used to
        self.assertEqual(self.tracker.collect_due(at), {"ultrasonic": 95.0})
        at = self.feed((-1,) * 31, at + 1)
        self.assertEqual(self.tracker.collect_due(at), {"ultrasonic": None})   # half a minute without an echo
        at = self.feed((39, 38, 37), 200)
        self.assertEqual(self.tracker.bin_level(at), 38.0)
        self.assertIsNone(self.tracker.bin_level(at + 8.5))       # silence
        at = self.feed((39, 38, 37), 300)
        self.assertEqual(self.tracker.bin_level(at), 38.0)
        self.tracker.mark_unavailable()                           # unplugged
        self.assertIsNone(self.tracker.bin_level(at))

    def test_gas_ends_only_clearly_below_its_threshold(self):
        def gas(value, at):
            for step in range(3):
                for name in ("mq4", "mq135", "mq137"):
                    self.tracker.ingest(name, value, at + step)
            return self.tracker.gas_alert(at + 2)
        self.assertFalse(gas(50, 100))                            # what the board reports at rest
        self.assertTrue(gas(700, 110))
        self.assertTrue(gas(640, 120))                            # within 10 % of the threshold
        self.assertFalse(gas(50, 130))
        self.assertTrue(gas(500, 140))                            # all three elevated
        self.assertTrue(gas(455, 150))
        self.assertFalse(gas(300, 160))
        self.assertTrue(gas(800, 170))
        self.assertFalse(self.tracker.gas_alert(190))             # nothing fresh any more

    def test_bin_needs_a_new_echo_after_ten_seconds_at_three_second_cadence(self):
        at = self.feed((40,) * 4, 100, step=3)
        self.assertEqual(at, 109)
        self.assertFalse(self.tracker.disposal_evidence(111).bin_qualified)
        self.tracker.ingest("ultrasonic", 40, 111.5)  # too soon for the next check
        self.assertFalse(self.tracker.disposal_evidence(111.5).bin_qualified)
        self.tracker.ingest("ultrasonic", 40, 112)
        self.assertTrue(self.tracker.disposal_evidence(112).bin_qualified)

    def test_one_stray_or_missed_echo_does_not_start_the_ten_seconds_again(self):
        for value in (76, 999, 0, -1):
            with self.subTest(value=value):
                self.tracker.mark_unavailable()
                self.feed((38,) * 4, 100, step=3)
                self.tracker.ingest("ultrasonic", value, 110)
                self.tracker.ingest("ultrasonic", 38, 112)
                self.assertTrue(self.qualified(112))

    def test_an_emptied_bin_or_a_silent_sensor_starts_the_ten_seconds_again(self):
        at = self.feed((38,) * 13, 100)
        self.assertTrue(self.qualified(at))
        at = self.feed((95,) * 20, at + 1)
        self.assertFalse(self.qualified(at))
        at = self.feed((38,) * 9, at + 1)
        self.assertFalse(self.qualified(at))
        at = self.feed((38,) * 5, at + 1)
        self.assertTrue(self.qualified(at))
        # A resumed UART stream must break the streak even if it went stale
        # between calls to the packet builder.
        self.tracker.ingest("ultrasonic", 38, at + 9)
        self.assertFalse(self.qualified(at + 9))

    def test_a_full_bin_starts_a_run_though_every_third_echo_is_a_second_bounce(self):
        """Owner, 2026-12-31: full, heavy or gas "MUST carry on by itself without human intervention"."""
        at = self.feed((95,) * 20, 100)
        for seconds, echo in enumerate((33, 34, 66) * 10, 1):
            self.tracker.ingest("ultrasonic", echo, at + seconds)
            if self.qualified(at + seconds):
                break
        self.assertTrue(10 <= seconds <= 25, seconds)

    def test_gas_needs_ten_seconds_of_high_samples_after_warmup(self):
        self.tracker.link_opened(100, warmup_s=4)
        for at in range(100, 114):
            self.tracker.ingest("mq4", 700, at)
            self.assertFalse(self.tracker.disposal_evidence(at).gas_qualified)
        self.assertFalse(self.tracker.disposal_evidence(114).gas_qualified)
        self.tracker.ingest("mq4", 700, 114)
        self.assertTrue(self.tracker.disposal_evidence(114).gas_qualified)
        self.assertFalse(self.tracker.disposal_evidence(123).gas_qualified)
        self.tracker.ingest("mq4", 700, 123)
        self.assertFalse(self.tracker.disposal_evidence(123).gas_qualified)

    def test_high_gas_cannot_be_confirmed_by_alternating_channels(self):
        for step in range(20):
            self.tracker.ingest("mq4", 700 if step % 2 else 50, step)
            self.tracker.ingest("mq137", 50 if step % 2 else 700, step)
            self.assertFalse(self.tracker.disposal_evidence(step).gas_qualified)

    def test_elevated_gas_needs_ten_seconds_of_overlapping_evidence(self):
        for step in range(14):
            self.tracker.ingest("mq4", 400, step)
            self.tracker.ingest("mq135", 500, step)
            self.assertFalse(self.tracker.disposal_evidence(step).gas_qualified)
            if step >= 3:
                self.tracker.ingest("mq137", 400, step)
            self.assertEqual(self.tracker.disposal_evidence(step).gas_qualified, step == 13)
        self.tracker.ingest("mq135", 499, 14)
        self.assertFalse(self.tracker.disposal_evidence(14).gas_qualified)


class SensorLineTests(unittest.TestCase):
    def setUp(self):
        self.lines = SensorLineMonitor(LABELS)

    def run_board(self, start, seconds, level=None):
        out = []
        for second in range(int(seconds)):
            now = start + second
            for label, value in (("MQ4", "53"), ("MQ137", "52"), ("MQ135", "52")):
                out.append(self.lines.line(f"{label}:{value}", LABELS[label], True, now))
            if level is not None:
                out.append(self.lines.line(level[0], "ultrasonic", level[1], now))
            out += self.lines.missing(now)
        return [message for message in out if message]

    def test_a_board_that_never_sends_the_level_is_named_once_in_ten_minutes(self):
        messages = self.run_board(1000, 600)
        self.assertEqual(len(messages), 1)
        self.assertIn("MQ4, MQ137, MQ135 but no ULTRASONIC line", messages[0])
        self.assertIn("wires", messages[0])
        self.assertEqual(self.lines.problem("ultrasonic", 1599), "missing")
        self.assertEqual(self.lines.problem("mq4", 1599), "")
        self.assertEqual(len(self.run_board(1600, 600)), 1)       # still missing: once more
        self.assertEqual(self.run_board(2200, 40, ("ULTRASONIC:74.5", True)),
                         ["Sensor board sends ULTRASONIC again"])
        self.assertEqual(self.lines.problem("ultrasonic", 2239), "")

    def test_a_value_that_is_no_reading_is_quoted(self):
        messages = self.run_board(1000, 120, ("ULTRASONIC:-1", False))
        self.assertEqual(messages, ['Sensor board sent "ULTRASONIC:-1": not a usable reading'])
        self.assertEqual(self.lines.problem("ultrasonic", 1119), "unusable")
        # A changing unusable number is the same news.
        for k in range(400):
            self.assertIsNone(self.lines.line(f"ULTRASONIC:{1000 + k}.5", "ultrasonic", False, 1120 + k))
        self.assertIsNotNone(self.lines.line("ULTRASONIC:1190", "ultrasonic", False, 1700))

    def test_line_noise_cannot_flood_the_log(self):
        said = [self.lines.line(f"x{k}\x07garbage", None, False, 1000 + k * 0.01) for k in range(5000)]
        self.assertEqual(sum(message is not None for message in said), SensorLineMonitor.UNKNOWN_LABELS)
        self.assertNotIn("\x07", said[0])
        self.assertIsNone(self.lines.line("", None, False, 2000))

    def test_a_silent_board_or_a_new_link_accuses_no_sensor(self):
        self.run_board(1000, 100)
        self.assertEqual(self.lines.missing(1200), [])            # all silent: not one sensor's wires
        self.assertEqual(self.lines.problem("ultrasonic", 1200), "")
        self.lines.reset()
        self.assertEqual(self.run_board(1300, 20), [])            # the first seconds prove nothing
        self.assertEqual(self.lines.problem("ultrasonic", 1319), "")

    def test_the_parts_list_says_which_wire_to_check(self):
        specs = SensorTransitionTracker().specs
        readings = {"ultrasonic": None, "mq4": 53, "mq137": 52, "mq135": 52}
        for problems, expected in (
                ({"ultrasonic": "missing"}, "no valid reading from level: the board sends no level line, "
                                            "check its wires there"),
                ({"ultrasonic": "unusable"}, "no valid reading from level: the board's level value is not "
                                             "usable (see Logs)"),
                ({}, "no valid reading from level"), (None, "no valid reading from level")):
            result = part_status.sensor_board_part(True, readings, specs, problems)
            self.assertEqual(result["state"], "caution")
            self.assertTrue(result["detail"].endswith(expected), result["detail"])
            self.assertLessEqual(len(result["detail"]), 120)


class AlertLogTests(unittest.TestCase):
    def setUp(self):
        self.reason = ""
        self.log = logging.getLogger("test_bin_alerts")
        self.alerts = BinAlerts(pi_reason=lambda: self.reason, log=self.log)

    def said(self, *lines):
        with self.assertLogs(self.log, "DEBUG") as caught:
            self.log.debug("-")
            for line in lines:
                self.assertTrue(self.alerts.observe(line), line)
        return [record.getMessage() for record in caught.records][1:]

    def test_each_threshold_is_logged_once_with_the_weight(self):
        self.alerts.note_weight(4.12)
        self.assertEqual(self.said("[AUTO ALARM:WEIGHT]", "[AUTO ALARM:WEIGHT]", "[AUTO ALARM:WEIGHT+GAS]"),
                         ["Buzzer alarm: weight threshold reached (4.12 kg)",
                          "Buzzer alarm: gas threshold reached"])
        self.assertEqual(self.alerts.mirror()["alarm"], "weight,gas")
        self.assertEqual(self.said("[AUTO ALARM:NONE]"),
                         ["Buzzer alarm ended: weight", "Buzzer alarm ended: gas"])
        self.assertEqual(self.alerts.mirror(), {"alarm": "", "waiting": "", "scale": ""})

    def test_why_nothing_starts_is_said_in_plain_words_and_once(self):
        said = self.said("[AUTO ALARM:WEIGHT]", "[AUTO WAIT:EMERGENCY_STOP]", "[AUTO WAIT:EMERGENCY_STOP]")
        self.assertEqual(said[1:], ["Automatic run waits: The emergency stop is on; GARBY releases it "
                                    "at the Base unless it was pressed during this alarm"])
        self.assertEqual(self.alerts.message(), "Weight threshold reached. The emergency stop is on; GARBY "
                                                "releases it at the Base unless it was pressed during this alarm.")
        self.reason = "GARBY stopped on the way. Use Continue or Reverse to start."
        self.assertEqual(self.said("[AUTO WAIT:NOT_OFFERED]"),
                         ["Automatic run waits: " + self.reason])
        self.assertEqual(self.said("[AUTO WAIT:NONE]"), [])
        self.assertEqual(self.alerts.message(), "")
        self.assertIn("starts by itself", self.said("[AUTO START]")[0])
        for reason in WAIT_TEXT:
            self.said(f"[AUTO WAIT:{reason}]")
            self.assertTrue(self.alerts.message())
            self.assertLessEqual(len(self.alerts.message()), 160)

    def test_a_lost_link_forgets_what_the_controller_said(self):
        self.said("[AUTO ALARM:BIN]", "[AUTO WAIT:HEADING]")
        self.alerts.disconnect()
        self.assertEqual(self.alerts.mirror()["alarm"], "")
        self.assertEqual(self.alerts.message(), "")

    def test_the_scale_is_explained(self):
        self.assertEqual(self.said("[LOAD RAW=360012 ZERO=100034 KG=2.60 STATE=OK]"),
                         ["Scale: 2.60 kg (raw 360012, zero 100034)"])
        for state in LOAD_TEXT:
            said = self.said(f"[LOAD RAW=-12 ZERO=0 KG=-1.00 STATE={state}]")
            self.assertEqual(said, [f"Scale: {LOAD_TEXT[state]} (raw -12, zero 0)"])
        self.assertEqual(self.alerts.mirror()["scale"], "HEAVY")

    def test_a_scale_switched_on_with_trash_in_the_bin_is_named(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "state" / "scale-zero.json"

            def power_on(zero):
                self.alerts = BinAlerts(log=self.log, zeros=ScaleZeros(path))
                return self.said(f"[LOAD RAW={zero} ZERO={zero} KG=0.00 STATE=OK]",
                                 f"[LOAD RAW={zero + 260000} ZERO={zero} KG=2.60 STATE=OK]")
            self.assertEqual(len(power_on(100_000)), 2)                      # the first: nothing to compare
            self.assertEqual(len(power_on(112_000)), 2)                      # 0.1 kg of drift
            said = power_on(510_000)                                         # 4.1 kg already inside
            self.assertEqual(len(said), 3)                                   # named once, not per weight
            self.assertIn("about 4.1 kg heavier than before", said[1])
            self.assertIn("empty it and restart GARBY", said[1])
            self.assertEqual(len(power_on(101_000)), 2)                      # emptied and restarted
            for _ in range(SCALE_ZEROS_KEPT):                                # a heavier bin for good
                power_on(300_000 + _)
            self.assertEqual(len(power_on(300_500)), 2)
            path.write_text("not json")
            self.assertEqual(len(power_on(900_000)), 2)                      # a lost history warns of nothing
        ScaleZeros(Path(directory) / "gone" / "scale-zero.json")             # and an unreadable one is no error

    def test_the_scale_factor_is_the_executors(self):
        header = (raspi_path.ROOT / "MAIN_EXECUTOR_CODE" / "MAIN_EXECUTOR_CODE.h").read_text()
        counts = float(re.search(r"LOAD_CELL_COUNTS_PER_KG = ([0-9.]+)f;", header).group(1))
        self.assertEqual(counts, SCALE_COUNTS_PER_KG)
        near = float(re.search(r"BIN_FULL_DISTANCE_CM = ([0-9.]+)f;", header).group(1))
        self.assertEqual(near, BIN_FULL_CM)

    def test_the_pi_names_its_own_thresholds_without_a_robot(self):
        with self.assertLogs(self.log, "INFO") as caught:
            self.alerts.note_sensor("BIN", True, "38.0 cm to the trash, threshold 40 cm")
            self.alerts.note_sensor("BIN", True, "37.0 cm to the trash, threshold 40 cm")
            self.alerts.note_sensor("BIN", False, "80.0 cm to the trash, threshold 40 cm")
        self.assertEqual([r.getMessage() for r in caught.records],
                         ["Threshold reached: bin level (38.0 cm to the trash, threshold 40 cm)",
                          "Threshold ended: bin level (80.0 cm to the trash, threshold 40 cm)"])

    def test_other_and_malformed_lines_are_left_alone(self):
        for line in ("[AUTO DISPOSAL:GAS]", "[AUTO ALARM:]", "[AUTO ALARM:WEIGHT+]", "[AUTO ALARM:SMOKE]",
                     "[AUTO WAIT:]", "[AUTO WAIT:emergency]", "[LOAD RAW=x ZERO=0 KG=0.00 STATE=OK]",
                     "LOAD_CELL:4.20", "[IDLE]", "[AUTO START:1]"):
            self.assertFalse(self.alerts.observe(line), line)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.runtime = load_runtime()
        self.clock = 1000.0
        patcher = patch.object(self.runtime.time, "monotonic", side_effect=lambda: self.clock)
        patcher.start()
        self.addCleanup(patcher.stop)

    def ready(self):
        runtime = self.runtime
        runtime.ble_connected.set()
        runtime.ble_notify_handler("[SYSTEM READY]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.ble_notify_handler("[DISPOSAL READY:1]")
        runtime.place_record.set_by_operator("POINT_A")

    def full_bin(self):
        for step in range(3):
            self.runtime.sensor_tracker.ingest("ultrasonic", 38, self.clock - 2 + step)

    def packet(self):
        return self.runtime._automatic_disposal_packet()

    def test_bin_cannot_qualify_on_cached_full_or_three_quick_echoes(self):
        self.ready()
        self.full_bin()
        self.assertEqual(self.packet(), "SENSOR:US=38.00|AUTO=1|Q=00")
        for elapsed in range(1, 13):
            self.runtime.sensor_tracker.ingest("ultrasonic", 999, self.clock + elapsed)
        self.clock += 12
        self.ready()
        self.assertEqual(self.packet(), "SENSOR:US=38.00|AUTO=1|Q=00")

    def test_gas_below_the_trigger_cannot_qualify_on_hysteresis(self):
        self.ready()
        tracker = self.runtime.sensor_tracker
        for elapsed in range(13):
            tracker.ingest("mq4", 700 if elapsed < 3 else 640, self.clock)
            self.assertTrue(elapsed < 2 or "|GAS=1" in self.packet())
            self.assertTrue(self.packet().endswith("|Q=00"))
            self.clock += 1

    def test_evidence_is_sent_whatever_stops_the_run(self):
        runtime = self.runtime
        for age in (12, 9, 6, 3, 0):
            runtime.sensor_tracker.ingest("ultrasonic", 38, self.clock - age)
        self.assertEqual(self.packet(), "SENSOR:US=38.00|AUTO=0|Q=10")             # no robot link
        self.ready()
        self.assertEqual(self.packet(), "SENSOR:US=38.00|AUTO=1|Q=10")
        for place in ("POINT_B", "IN_TRANSIT"):
            if place == "POINT_B":
                runtime.place_record.set_by_operator(place)
            else:
                runtime.place_record.on_state("OUTBOUND")
            self.assertEqual(self.packet(), "SENSOR:US=38.00|AUTO=0|Q=10")
            self.assertTrue(runtime.automatic_run_blocker())
        runtime.place_record.set_by_operator("POINT_A")
        runtime.request_operator_action("ESTOP")
        self.assertEqual(self.packet(), "SENSOR:US=38.00|AUTO=0|Q=10")
        self.assertIn("emergency stop", runtime.automatic_run_blocker())

    def bin_reads(self, distance, seconds):
        """Echoes once a second, the SENSOR frame built after each, as with the controllers linked."""
        for _ in range(seconds):
            self.clock += 1.0
            self.runtime.sensor_tracker.ingest("ultrasonic", distance, self.clock)
            for line in ("[SYSTEM READY]", "[IDLE]", "[DISPOSAL READY:1]"):
                self.runtime.ble_notify_handler(line)
            frame = self.packet()
        return frame

    def test_a_bin_brought_back_full_starts_no_run_until_it_is_emptied(self):
        """Owner, 2026-12-24: "when garby runs from Base to Collection Point and then go back to
        base it randomly runs again going to Collection on its own"."""
        runtime = self.runtime
        self.ready()
        runtime.ble_notify_handler("[RUNNING]")
        runtime.ble_notify_handler("[RETURNING]")
        runtime.ble_notify_handler("[IDLE]")
        runtime.ble_notify_handler("[RETURN COMPLETE]")
        self.assertIn("AUTO=0", self.bin_reads(34, 15))
        self.assertIn("not emptied", runtime.automatic_run_blocker())
        self.assertFalse(runtime.release_stop_for_threshold())
        # The controllers and the Pi restarted, a link lost for a minute: still the same full bin.
        runtime.place_record = type(runtime.place_record)(runtime.place_record.path)
        self.clock += 60.0
        self.assertIn("AUTO=0", self.bin_reads(34, 15))
        # Emptied: ten seconds of it, then the next full bin starts a run as before.
        self.assertIn("AUTO=0", self.bin_reads(93, 15))
        self.assertIn("AUTO=1", self.bin_reads(93, 8))
        self.assertIn("AUTO=1|Q=10", self.bin_reads(34, 15))

    def test_go_or_the_place_set_by_hand_ends_the_wait_for_an_emptied_bin(self):
        for release in (lambda: self.runtime.set_route_place_by_hand("POINT_A"),
                        lambda: self.runtime.ble_notify_handler("[RUNNING]")):
            self.ready()
            self.runtime.place_record.on_state("RETURNING")
            self.runtime.place_record.on_return_complete()
            self.assertIn("AUTO=0", self.bin_reads(34, 5))
            release()
            self.assertFalse(self.runtime.place_record.bin_to_empty)

    def test_an_offer_needs_a_fresh_idle_robot_at_the_base(self):
        self.ready()
        self.assertEqual(self.packet(), "SENSOR:US=999|AUTO=1|Q=00")
        self.clock += 8.0                                                        # nothing heard since
        self.assertEqual(self.packet(), "SENSOR:US=999|AUTO=0|Q=00")
        self.ready()
        self.assertEqual(self.packet(), "SENSOR:US=999|AUTO=1|Q=00")
        self.runtime.ble_notify_handler("[RUNNING]")
        self.assertEqual(self.packet(), "SENSOR:US=999|AUTO=0|Q=00")
        self.runtime.app_shutting_down.set()
        try:
            self.assertIn("stopping", self.runtime.automatic_run_blocker())
        finally:
            self.runtime.app_shutting_down.clear()

    def test_setting_the_place_to_base_by_hand_arms_the_executor_for_a_moment(self):
        runtime = self.runtime
        self.ready()
        self.assertEqual(runtime.set_route_place_by_hand("POINT_B"), (True, ""))
        self.assertNotIn("ARM", self.packet())
        self.assertEqual(runtime.set_route_place_by_hand("POINT_A"), (True, ""))
        self.assertEqual(self.packet(), "SENSOR:US=999|AUTO=1|ARM=1|Q=00")
        self.clock += runtime.AUTO_ARM_S + 0.1
        self.assertNotIn("ARM", self.packet())

    def test_the_phone_and_the_log_say_why_a_full_bin_waits(self):
        runtime = self.runtime
        self.ready()
        runtime.ble_notify_handler("LOAD_CELL:4.30")
        with self.assertLogs(runtime.logger, "WARNING") as caught:
            runtime.ble_notify_handler("[AUTO ALARM:WEIGHT]")
            runtime.place_record.on_state("OUTBOUND")                            # carried, or stopped on the way
            runtime.ble_notify_handler("[AUTO WAIT:NOT_OFFERED]")
        text = " ".join(record.getMessage() for record in caught.records)
        self.assertIn("weight threshold reached (4.30 kg)", text)
        self.assertIn("stopped on the way", text)
        mirror = runtime.build_operator_mirror()
        self.assertTrue(mirror["message"].startswith("Weight threshold reached. GARBY stopped on the way"))
        self.assertEqual(mirror["automation"]["alarm"], "weight")
        self.assertFalse(cc.mirror_changed(mirror, runtime.build_operator_mirror()))
        runtime.publish_robot_state("UNKNOWN")
        self.assertEqual(runtime.build_operator_mirror()["automation"]["alarm"], "")

    # A threshold releases a stop that was on before it (owner, 2026-12-03: "bypass release
    # stop if the gas, bin distance, and loadcell reached its threshold").
    def stop_on(self):
        """GARBY idle at the Base with an emergency stop the controllers confirm."""
        self.ready()
        self.runtime.ble_notify_handler("[OP STATUS:1:ESTOP=1:SONAR=1:RESUME=0]")

    def requested(self):
        pending = self.runtime.operator_control._pending
        return pending["action"] if pending else ""

    def alarm(self, reason="EMERGENCY_STOP"):
        self.clock += 1
        self.runtime.ble_notify_handler("[AUTO ALARM:BIN]")
        self.runtime.ble_notify_handler(f"[AUTO WAIT:{reason}]")

    def test_a_threshold_releases_a_stop_that_was_on_before_it(self):
        runtime = self.runtime
        self.stop_on()
        with self.assertLogs(runtime.logger, "WARNING") as caught:
            self.alarm()
        self.assertEqual(self.requested(), "RELEASE")
        self.assertIn("RELEASE (from the threshold alarm)", " ".join(r.getMessage() for r in caught.records))

    def test_the_stop_stays_on_where_the_run_could_not_start(self):
        runtime = self.runtime
        self.stop_on()
        self.alarm("MOVED_BY_HAND")                                              # the executor's own reason
        self.assertEqual(self.requested(), "")
        runtime.place_record.set_by_operator("POINT_B")
        self.alarm()
        self.assertEqual(self.requested(), "")
        runtime.place_record.set_by_operator("POINT_A")
        runtime._auto_start_hold_from = self.clock                               # just started
        self.alarm()
        self.assertEqual(self.requested(), "")
        runtime._auto_start_hold_from = float("-inf")
        self.alarm()
        self.assertEqual(self.requested(), "RELEASE")

    def test_a_stop_pressed_during_the_alarm_stays_on_until_the_alarm_ends(self):
        runtime = self.runtime
        self.stop_on()
        runtime.ble_notify_handler("[AUTO ALARM:WEIGHT]")
        self.clock += 1
        runtime.request_operator_action("ESTOP")                                 # the operator's answer
        control = runtime.operator_control
        packet = control.next_packet(True)
        control.mark_sent(packet)
        runtime.ble_notify_handler(f"[OP ACK:{packet[4:-1].split(':')[0]}:ESTOP]")
        runtime.ble_notify_handler("[OP STATUS:1:ESTOP=1:SONAR=1:RESUME=0]")
        runtime.ble_connected.clear()                                            # a link drop keeps it
        runtime.bin_alerts.disconnect()
        self.stop_on()
        for _ in range(3):
            self.alarm()
            self.assertEqual(self.requested(), "")
        runtime.ble_notify_handler("[AUTO ALARM:NONE]")
        self.alarm()                                                             # a new alarm
        self.assertEqual(self.requested(), "RELEASE")

    def test_threshold_lines_grant_nothing_and_stay_out_of_the_window_log(self):
        runtime = self.runtime
        self.ready()
        while not runtime.ble_recv_queue.empty():
            runtime.ble_recv_queue.get_nowait()
        state, ready_at = runtime._robot_state, runtime._disposal_ready_at
        for line in ("[AUTO ALARM:WEIGHT+BIN+GAS]", "[AUTO WAIT:HEADING]", "[AUTO START]",
                     "[LOAD RAW=1 ZERO=2 KG=0.00 STATE=OK]"):
            runtime.ble_notify_handler(line)
        self.assertEqual((runtime._robot_state, runtime._disposal_ready_at), (state, ready_at))
        self.assertTrue(runtime.ble_recv_queue.empty())

    def test_the_serial_reader_logs_what_the_board_sends(self):
        runtime = self.runtime
        stop = threading.Event()
        script = [b"Sensor board ready\r\n"]
        for _ in range(40):
            script += [b"MQ4:53\r\n", b"MQ137:52\r\n", b"MQ135:52\r\n", b"ULTRASONIC:-1\r\n"]
        lines = iter(script)

        def readline(_size=None):
            line = next(lines, None)
            self.clock += 0.25
            if line is None:
                stop.set()
                return b""
            return line

        runtime.find_sensor_port = lambda: "/dev/ttyUSB-test"
        runtime.serial.Serial = lambda **_kwargs: types.SimpleNamespace(
            readline=readline, reset_input_buffer=lambda: None, close=lambda: None)
        with self.assertLogs(runtime.logger, "INFO") as caught:
            runtime.receiveSerial(stop)
        messages = [record.getMessage() for record in caught.records]
        self.assertIn('Sensor board line not recognised: "Sensor board ready"', messages)
        self.assertEqual(messages.count('Sensor board sent "ULTRASONIC:-1": not a usable reading'), 1)
        detail = runtime.part_status.sensor_board_part(
            True, dict(runtime.latest_sensor_readings), runtime.SENSOR_SPECS,
            {"ultrasonic": runtime.sensor_lines.problem("ultrasonic", self.clock)})["detail"]
        self.assertIn("level value is not usable", detail)

    def test_a_full_bin_is_logged_by_the_serial_reader_without_a_robot(self):
        runtime = self.runtime
        stop = threading.Event()
        lines = iter([b"ULTRASONIC:38.0\r\n"] * 9 + [b"ULTRASONIC:broken\r\n"] +
                     [b"ULTRASONIC:38.0\r\n"] * 13 + [b"ULTRASONIC:98.0\r\n"] * 10)
        qualified_at = []

        def readline(_size=None):
            line = next(lines, None)
            if runtime.sensor_tracker.disposal_evidence(self.clock).bin_qualified:
                qualified_at.append(self.clock)
            self.clock += 1
            if line is None:
                stop.set()
                return b""
            return line

        runtime.find_sensor_port = lambda: "/dev/ttyUSB-test"
        runtime.serial.Serial = lambda **_kwargs: types.SimpleNamespace(
            readline=readline, reset_input_buffer=lambda: None, close=lambda: None)
        with self.assertLogs(runtime.logger, "INFO") as caught:
            runtime.receiveSerial(stop)
        messages = [record.getMessage() for record in caught.records]
        self.assertEqual(qualified_at[0], 1023.0)  # twelve seconds from the first echo after corruption
        self.assertEqual([m for m in messages if m.startswith("Threshold")],
                         ["Threshold reached: bin level (38.0 cm to the trash, threshold 40 cm)",
                          "Threshold ended: bin level (98.0 cm to the trash, threshold 40 cm)"])


if __name__ == "__main__":
    unittest.main()
