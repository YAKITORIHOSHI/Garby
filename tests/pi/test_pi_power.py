"""Danger tab (owner, 2026-11-18): shut down or reboot the Pi alone, and start GARBY at boot.

The owner: "Danger TAB: Consist of ShutDown RasPi and Reboot RasPi -> 'sudo systemctl'" and
"Add a startup function that will start the app on start/startup."
"""
import raspi_path  # noqa: F401  (puts the deployable RasPi/ folder on sys.path)
from pathlib import Path
import subprocess
import tempfile
import threading
import types
import unittest
from unittest.mock import patch

import cloud_control as cc
import install_startup
from operator_support import OperatorControl, StopLatchStore, reboot_pi
import pi_power
from test_cloud_control import NOW, FakeManager, request
from test_runtime import load_runtime


def completed(returncode=0, stdout="", stderr=""):
    return types.SimpleNamespace(returncode=returncode, stdout=stdout, stderr=stderr)


class Recorder:
    """subprocess.run stand-in: records every command, answers from a script."""

    def __init__(self, *answers):
        self.calls = []
        self.answers = list(answers)

    def __call__(self, command, **kwargs):
        self.calls.append((command, kwargs))
        answer = self.answers.pop(0) if self.answers else completed()
        if isinstance(answer, Exception):
            raise answer
        return answer


# `sudo -n -l` on this Pi after `install_startup.py` (2026-11-18).
LISTING = """Matching Defaults entries for garby on garby-desktop:
    env_reset, mail_badpass, secure_path=/usr/local/sbin\\:/usr/local/bin\\:/usr/sbin\\:/usr/bin, use_pty

User garby may run the following commands on garby-desktop:
    (ALL : ALL) ALL
    (root) NOPASSWD: /usr/bin/systemctl poweroff, /usr/bin/systemctl reboot
"""


def listing(*rules):
    return completed(0, "User garby may run the following commands on garby-desktop:\n"
                     + "".join(f"    {rule}\n" for rule in rules))


class PowerCommandTests(unittest.TestCase):
    def test_sudo_is_asked_without_running_anything_and_never_prompts(self):
        run = Recorder(completed(0, LISTING))
        self.assertTrue(pi_power.permitted("poweroff", run=run))
        command, kwargs = run.calls[0]
        self.assertEqual(command, ["sudo", "-n", "-l"])
        self.assertFalse(kwargs["check"])
        self.assertEqual(kwargs["env"]["LC_ALL"], "C")           # the listing is parsed in English
        self.assertTrue(pi_power.permitted("reboot", run=Recorder(completed(0, LISTING))))
        run = Recorder(completed(1, "", "sudo: a password is required"))
        self.assertFalse(pi_power.permitted("reboot", run=run))
        self.assertFalse(pi_power.permitted("reboot", run=Recorder(FileNotFoundError("sudo"))))
        self.assertFalse(pi_power.permitted("reboot", run=Recorder(subprocess.TimeoutExpired("sudo", 5))))
        # Only the two verbs: nothing else is ever asked about, let alone run.
        run = Recorder()
        self.assertFalse(pi_power.permitted("halt", run=run))
        self.assertEqual(run.calls, [])
        run = Recorder()
        self.assertFalse(pi_power.permitted("halt --force", run=run))
        self.assertEqual(run.calls, [])
        with self.assertRaises(ValueError):
            pi_power.power("kexec", run=run)
        self.assertEqual(run.calls, [])

    def test_only_a_password_free_root_rule_for_that_verb_counts(self):
        # Found once the rule was installed: `sudo -n -l <command>` said "allowed" for halt and
        # /bin/true too, because "%sudo ALL" permits them with a password.
        self.assertFalse(pi_power.permitted("poweroff", run=Recorder(listing("(ALL : ALL) ALL"))))
        self.assertTrue(pi_power.permitted("reboot", run=Recorder(listing("(ALL) NOPASSWD: ALL"))))
        one = listing("(ALL : ALL) ALL", "(root) NOPASSWD: /usr/bin/systemctl poweroff")
        self.assertTrue(pi_power.permitted("poweroff", run=Recorder(one)))
        self.assertFalse(pi_power.permitted("reboot", run=Recorder(one)))
        mixed = listing("(root) NOPASSWD: /usr/bin/systemctl poweroff, PASSWD: /usr/bin/systemctl reboot")
        self.assertTrue(pi_power.permitted("poweroff", run=Recorder(mixed)))
        self.assertFalse(pi_power.permitted("reboot", run=Recorder(mixed)))
        other_user = listing("(backup) NOPASSWD: /usr/bin/systemctl reboot")
        self.assertFalse(pi_power.permitted("reboot", run=Recorder(other_user)))
        prefix_only = listing("(root) NOPASSWD: /usr/bin/systemctl poweroff --force")
        self.assertFalse(pi_power.permitted("poweroff", run=Recorder(prefix_only)))
        tags = listing("(root) SETENV: NOPASSWD: /usr/bin/systemctl reboot")
        self.assertTrue(pi_power.permitted("reboot", run=Recorder(tags)))

    def test_power_runs_exactly_sudo_systemctl_and_reports_a_refusal(self):
        run = Recorder(completed(0))
        pi_power.power("poweroff", run=run)
        self.assertEqual(run.calls[0][0], ["sudo", "-n", "/usr/bin/systemctl", "poweroff"])
        run = Recorder(completed(1, "", "sudo: a password is required"))
        with self.assertRaisesRegex(RuntimeError, "password is required"):
            pi_power.power("reboot", run=run)
        self.assertEqual(run.calls[0][0], ["sudo", "-n", "/usr/bin/systemctl", "reboot"])

    def test_boot_start_and_running_service(self):
        self.assertTrue(pi_power.boot_start(run=Recorder(completed(0, "enabled\n"))))
        self.assertFalse(pi_power.boot_start(run=Recorder(completed(1, "disabled\n"))))
        self.assertFalse(pi_power.boot_start(run=Recorder(completed(4, "not-found\n"))))   # this Pi today
        self.assertIsNone(pi_power.boot_start(run=Recorder(completed(1, "static\n"))))
        self.assertIsNone(pi_power.boot_start(run=Recorder(OSError("no systemctl"))))
        with tempfile.TemporaryDirectory() as directory:
            terminal = Path(directory) / "terminal"
            terminal.write_text("0::/user.slice/user-1000.slice/session-3.scope\n")
            service = Path(directory) / "service"
            service.write_text("0::/system.slice/garby-bridge.service\n")
            run = Recorder(completed(0))
            self.assertTrue(pi_power.service_active(run=run, cgroup_path=str(terminal)))
            self.assertEqual(run.calls[0][0], ["/usr/bin/systemctl", "is-active", "--quiet",
                                               "garby-bridge.service"])
            self.assertFalse(pi_power.service_active(run=Recorder(completed(3)), cgroup_path=str(terminal)))
            # The service itself, failing on a lock someone else holds, must not blame itself.
            self.assertFalse(pi_power.service_active(run=Recorder(completed(0)), cgroup_path=str(service)))

    def test_coordinated_restart_prefers_the_sudo_rule_then_the_polkit_one(self):
        run = Recorder(completed(0, LISTING), completed(0))
        with patch("subprocess.run", run):
            reboot_pi()
        self.assertEqual([call[0] for call in run.calls],
                         [["sudo", "-n", "-l"], ["sudo", "-n", "/usr/bin/systemctl", "reboot"]])
        run = Recorder(completed(1, "", "sudo: a password is required"), completed(0))
        with patch("subprocess.run", run):
            reboot_pi()
        self.assertEqual(run.calls[1][0], ["systemctl", "--no-ask-password", "reboot"])


class DryRunTests(unittest.TestCase):
    def test_the_test_suite_can_never_power_off_this_pi(self):
        self.assertEqual(__import__("os").environ.get(pi_power.DRY_RUN_ENV), "1")
        for verb in ("poweroff", "reboot"):
            with self.assertRaisesRegex(RuntimeError, "not run: sudo -n /usr/bin/systemctl " + verb):
                pi_power.power(verb)
        with self.assertRaisesRegex(RuntimeError, "not run: systemctl --no-ask-password reboot"), \
                patch.object(pi_power, "permitted", return_value=False):
            reboot_pi()


class PowerGateTests(unittest.TestCase):
    def setUp(self):
        self.control = OperatorControl()

    def report(self, *, stopped, now=100, state="IDLE"):
        self.control.note_state(state, now)
        self.control.notification(f"[OP STATUS:1:ESTOP={int(stopped)}:SONAR=1]", now)

    def test_on_its_way_connected_controllers_must_confirm_the_stop_first(self):
        self.assertFalse(self.control.status(True, 100)["can_power_pi"])   # nothing reported yet
        self.assertEqual(self.control.pi_power_request("PI_SHUTDOWN", True, 100),
                         (False, "waiting for the controllers to confirm the emergency stop"))
        for moving in ("OUTBOUND", "RETURNING", "REVERSING", "TESTING", "FAULT"):
            with self.subTest(state=moving):
                self.report(stopped=False, state=moving)
                self.assertFalse(self.control.status(True, 100)["can_power_pi"])
                self.assertEqual(self.control.pi_power_request("PI_REBOOT", True, 100),
                                 (False, "apply the emergency stop first; the controllers must confirm it"))
                self.assertFalse(self.control.blocks_motion())
        self.report(stopped=True)
        self.assertTrue(self.control.status(True, 100)["can_power_pi"])
        self.assertEqual(self.control.pi_power_request("PI_SHUTDOWN", True, 100), (True, ""))

    def test_parked_it_needs_no_emergency_stop_and_is_ready_after_the_restart(self):
        # Owner, 2026-11-25: the stop the shutdown needed stayed latched through every
        # power-on, so nothing ran by itself until someone released it.
        for parked in ("IDLE", "AT_DESTINATION"):
            with self.subTest(state=parked), tempfile.TemporaryDirectory() as directory:
                store = StopLatchStore(Path(directory) / "operator-stop")
                self.control = OperatorControl(store)
                self.report(stopped=False, state=parked)
                self.assertTrue(self.control.status(True, 100)["can_power_pi"])
                self.assertEqual(self.control.pi_power_request("PI_SHUTDOWN", True, 100), (True, ""))
                self.assertTrue(self.control.blocks_motion())      # nothing moves meanwhile
                self.assertFalse(self.control.local_stop)
                self.assertIn("GARBY stays parked", self.control.status(True, 100)["message"])
                self.assertFalse(store.load())
                self.assertFalse(OperatorControl(store).local_stop)  # armed after the power-on
                self.control.pi_power_result("sudo: a password is required")
                self.assertFalse(self.control.blocks_motion())
                self.assertNotIn("STOP", self.control.status(True, 101)["message"])

    def test_an_old_idle_report_is_not_a_parked_robot(self):
        self.report(stopped=False)
        self.control.notification("[OP STATUS:1:ESTOP=0:SONAR=1]", 110)
        self.assertFalse(self.control.status(True, 110)["can_power_pi"])

    def test_a_pressed_stop_the_controllers_have_not_confirmed_is_no_parked_robot(self):
        self.report(stopped=False)
        self.control.request("ESTOP", True, 100)
        self.control.status(True, 106)                      # its answer never came
        self.report(stopped=False, now=106)
        self.assertFalse(self.control.status(True, 106)["can_power_pi"])
        self.assertTrue(self.control.local_stop)

    def test_a_stop_someone_pressed_stays_latched_through_the_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            store = StopLatchStore(Path(directory) / "operator-stop")
            self.control = OperatorControl(store)
            self.report(stopped=False)
            stop = self.control.request("ESTOP", True, 100)
            self.assertFalse(self.control.status(True, 100)["can_power_pi"])  # not confirmed yet
            self.control.mark_sent(stop, 100)
            self.control.notification(f"[OP ACK:{stop[1:-1].split(':')[1]}:ESTOP]", 100)
            self.report(stopped=True)
            self.assertEqual(self.control.pi_power_request("PI_REBOOT", True, 100), (True, ""))
            self.assertTrue(OperatorControl(store).local_stop)

    def test_a_committed_power_action_holds_everything_else_until_it_fails(self):
        self.report(stopped=True)
        self.assertEqual(self.control.pi_power_request("PI_REBOOT", True, 100), (True, ""))
        status = self.control.status(True, 100)
        self.assertTrue(status["pending"])
        self.assertFalse(status["can_release"] or status["can_reset"] or status["can_power_pi"]
                         or status["can_configure"])
        self.assertIn("Pi reboot requested", status["message"])
        self.assertTrue(self.control.blocks_motion())
        self.assertIsNone(self.control.request("RELEASE", True, 100))
        self.assertIsNone(self.control.request("REBOOT", True, 100))
        self.assertEqual(self.control.pi_power_request("PI_SHUTDOWN", True, 100),
                         (False, "another action is still in progress"))
        # A stop still latches (it only ever stops).
        stop = self.control.request("ESTOP", True, 100)
        self.assertIsNotNone(stop)
        self.control.mark_sent(stop, 100)
        self.control.notification(f"[OP ACK:{stop[1:-1].split(':')[1]}:ESTOP]", 100)
        self.control.pi_power_result("sudo: a password is required")
        status = self.control.status(True, 101)
        self.assertIn("Pi reboot failed", status["message"])
        self.assertIn("install_startup.py", status["message"])
        self.assertIn("STOP remains latched", status["message"])
        self.assertTrue(self.control.local_stop)

    def test_a_link_lost_on_the_way_latches_the_stop_itself_and_keeps_it(self):
        for moving in ("OUTBOUND", "RETURNING", "REVERSING", "TESTING", "FAULT"):
            with self.subTest(state=moving), tempfile.TemporaryDirectory() as directory:
                store = StopLatchStore(Path(directory) / "operator-stop")
                self.control = OperatorControl(store)
                self.report(stopped=False, state=moving)
                self.control.disconnect()
                self.assertFalse(self.control.local_stop)
                self.assertTrue(self.control.status(False, 100)["can_power_pi"])
                self.assertEqual(self.control.pi_power_request("PI_SHUTDOWN", False, 100), (True, ""))
                self.assertTrue(self.control.local_stop)
                self.assertTrue(store.load())                   # still latched after the reboot
                self.assertTrue(OperatorControl(store).local_stop)

    def test_a_link_lost_while_parked_latches_nothing(self):
        # The robot switched off first, then the Pi from the phone: an ordinary evening.
        for state in (None, "IDLE", "AT_DESTINATION"):
            with self.subTest(state=state), tempfile.TemporaryDirectory() as directory:
                store = StopLatchStore(Path(directory) / "operator-stop")
                self.control = OperatorControl(store)
                if state:
                    self.report(stopped=False, state=state)
                    self.control.disconnect()
                self.assertEqual(self.control.pi_power_request("PI_SHUTDOWN", False, 100), (True, ""))
                self.assertTrue(self.control.blocks_motion())
                self.assertFalse(OperatorControl(store).local_stop)

    def test_a_stop_that_cannot_be_stored_refuses(self):
        class BrokenStore:
            def load(self):
                return False

            def save(self, stopped):
                raise OSError("read-only file system")
        self.control = OperatorControl(BrokenStore())
        self.control.note_state("OUTBOUND", 90)
        self.assertEqual(self.control.pi_power_request("PI_REBOOT", False, 100),
                         (False, "stop state storage failed; the stop could not be kept latched"))
        self.assertFalse(self.control.status(False, 100)["can_power_pi"])
        with self.assertRaises(ValueError):
            self.control.pi_power_request("REBOOT", False, 100)


class PowerRelayTests(unittest.TestCase):
    def relay(self, answer):
        self.started = []
        self.asked = []

        def pi(action):
            self.asked.append(action)
            accepted, reason = answer
            return accepted, reason, (lambda: self.started.append(action)) if accepted else None
        return cc.OperatorRelay(lambda action: (None, "not for the controllers"), lambda i: None,
                                lambda g, e: (True, ""), pi_power=pi)

    def test_accepted_is_written_before_the_shutdown_starts(self):
        order = []

        class Watched(FakeManager):
            def finish_operator(self, device_id, command, status, reason=""):
                order.append(("finish", status))
                return super().finish_operator(device_id, command, status, reason)
        manager = Watched(request("PI_SHUTDOWN"))
        relay = cc.OperatorRelay(lambda action: (None, ""), lambda i: None, lambda g, e: (True, ""),
                                 pi_power=lambda action: (True, "", lambda: order.append(("start", action))))
        relay.poll(manager, "garby", manager.command, NOW)
        self.assertEqual(order, [("finish", "accepted"), ("start", "PI_SHUTDOWN")])
        self.assertEqual(manager.command["status"], "accepted")
        relay.poll(manager, "garby", manager.command, NOW + 1_000)
        self.assertEqual(len(order), 2)                    # acted on once

    def test_a_refusal_carries_its_reason_and_starts_nothing(self):
        manager = FakeManager(request("PI_REBOOT"))
        self.relay((False, "apply the emergency stop first")).poll(manager, "garby", manager.command, NOW)
        self.assertEqual((manager.command["status"], manager.command["reason"]),
                         ("failed", "apply the emergency stop first"))
        self.assertEqual(self.started, [])

    def test_a_lost_outcome_write_does_not_cancel_a_committed_shutdown(self):
        class Offline(FakeManager):
            def finish_operator(self, *args, **kwargs):
                raise ConnectionError("cloud gone")
        manager = Offline(request("PI_SHUTDOWN"))
        with self.assertRaises(ConnectionError):
            self.relay((True, "")).poll(manager, "garby", manager.command, NOW)
        self.assertEqual(self.started, ["PI_SHUTDOWN"])

    def test_old_requests_and_old_robot_software(self):
        manager = FakeManager(request("PI_SHUTDOWN", age_ms=cc.ACTION_MAX_AGE_MS + 1))
        self.relay((True, "")).poll(manager, "garby", manager.command, NOW)
        self.assertEqual((manager.command["reason"], self.asked), ("expired_request", []))
        self.assertIsNone(cc.command_problem(request("PI_REBOOT"), NOW))
        manager = FakeManager(request("PI_REBOOT"))
        cc.OperatorRelay(lambda a: ("1", ""), lambda i: None, lambda g, e: (True, "")).poll(
            manager, "garby", manager.command, NOW)
        self.assertEqual(manager.command["reason"], "pi_power_unavailable")

    def test_the_mirror_says_whether_the_pi_may_be_powered_off(self):
        mirror = cc.operator_mirror({"can_power_pi": True}, robot_state="IDLE", front_read_only=False,
                                    back_read_only=False, read_only_allowed=True, motion_hold="",
                                    zones=(), route_leg="", people=0, objects=0,
                                    launcher={"bootStart": False}, now_ms=NOW)
        self.assertIs(mirror["canPowerPi"], True)
        self.assertIs(mirror["launcher"]["bootStart"], False)
        self.assertIs(cc.operator_mirror({}, robot_state="IDLE", front_read_only=False,
                                         back_read_only=False, read_only_allowed=True, motion_hold="",
                                         zones=(), route_leg="", people=0, objects=0, launcher={},
                                         now_ms=NOW)["canPowerPi"], False)


class RuntimePowerTests(unittest.TestCase):
    def setUp(self):
        self.runtime = load_runtime()
        self.runtime.operator_control = OperatorControl()

    def test_refused_without_the_sudo_rule_and_nothing_latches(self):
        runtime = self.runtime
        with patch.object(pi_power, "permitted", return_value=False):
            accepted, reason, then = runtime.cloud_pi_power("PI_SHUTDOWN")
        self.assertEqual((accepted, then), (False, None))
        self.assertIn("install_startup.py", reason)
        self.assertFalse(runtime.operator_control.local_stop)

    def test_accepted_then_sudo_systemctl_after_the_delay(self):
        runtime = self.runtime
        runtime.ble_connected.clear()                       # no controller link
        ran = []
        with patch.object(pi_power, "permitted", return_value=True):
            accepted, reason, then = runtime.cloud_pi_power("PI_REBOOT")
        self.assertEqual((accepted, reason), (True, ""))
        self.assertFalse(runtime.operator_control.local_stop)   # never seen on its way
        self.assertTrue(runtime.operator_control.blocks_motion())
        with patch.object(pi_power, "START_DELAY_S", 0.0), \
                patch.object(pi_power, "power", side_effect=lambda verb: ran.append(verb)):
            then()
            for thread in threading.enumerate():
                if thread.name == "phone-pi-power":
                    thread.join(5)
        self.assertEqual(ran, ["reboot"])

    def test_a_failed_systemctl_frees_the_controls_and_says_why(self):
        runtime = self.runtime
        runtime.ble_connected.clear()
        with patch.object(pi_power, "permitted", return_value=True):
            runtime.cloud_pi_power("PI_SHUTDOWN")
        with patch.object(pi_power, "START_DELAY_S", 0.0), \
                patch.object(pi_power, "power", side_effect=RuntimeError("Failed to power off")), \
                self.assertLogs(runtime.logger, "ERROR"):
            runtime._pi_power_after_reply("poweroff", "shutdown")
        status = runtime.operator_control.status(False)
        self.assertIn("Pi shutdown failed: Failed to power off", status["message"])
        self.assertTrue(status["can_power_pi"])
        self.assertIn("canPowerPi", runtime.build_operator_mirror())

    def test_a_stopping_bridge_powers_nothing_off(self):
        runtime = self.runtime
        runtime.ble_connected.clear()
        with patch.object(pi_power, "permitted", return_value=True):
            runtime.cloud_pi_power("PI_SHUTDOWN")
        runtime.serial_stop.set()
        try:
            with patch.object(pi_power, "power") as power:
                runtime._pi_power_after_reply("poweroff", "shutdown")
            power.assert_not_called()
        finally:
            runtime.serial_stop.clear()


class StartupInstallTests(unittest.TestCase):
    def test_unit_runs_this_checkout_headless_with_an_optional_settings_file(self):
        directory = Path(install_startup.__file__).resolve().parent
        unit = install_startup.build_unit(directory, "robot", Path("/etc/default/garby-bridge"))
        self.assertIn("User=robot\n", unit)
        self.assertIn(f'ExecStart=/bin/bash "{directory}/run_headless.sh" run\n', unit)
        self.assertIn(f'ExecStartPre=/bin/bash "{directory}/run_bridge.sh" --check-runtime\n', unit)
        self.assertIn("EnvironmentFile=-/etc/default/garby-bridge\n", unit)
        self.assertIn("WantedBy=multi-user.target", unit)
        self.assertNotIn("/home/garby/GARBY/", unit)

    def test_sudo_rule_allows_exactly_poweroff_and_reboot_for_the_robot_account(self):
        directory = Path(install_startup.__file__).resolve().parent
        rules = [line for line in install_startup.build_sudoers(directory, "robot").splitlines()
                 if line and not line.startswith("#")]
        self.assertEqual(rules, ["robot ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff, "
                                 "/usr/bin/systemctl reboot"])
        for bad in ("root ALL=(ALL) ALL", "robot\n%sudo", "Robot", "a b", ""):
            with self.assertRaises(ValueError):
                install_startup.build_sudoers(directory, bad)

    def test_output_writes_a_reviewable_unit_without_root(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "garby-bridge.service"
            account = types.SimpleNamespace(pw_uid=1000)
            with patch.object(install_startup.pwd, "getpwnam", return_value=account), \
                    patch.object(install_startup.os, "geteuid", return_value=1000):
                with patch("builtins.print"):
                    install_startup.main(["--user", "garby", "--output", str(target)])
                self.assertIn("run_headless.sh", target.read_text())
                with patch("sys.stderr"), self.assertRaises(SystemExit):
                    install_startup.main(["--user", "garby"])     # installing needs sudo


if __name__ == "__main__":
    unittest.main()
