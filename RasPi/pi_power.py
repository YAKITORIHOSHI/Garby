"""Shut down or reboot the Raspberry Pi alone, from the phone (2026-11-18).

The owner: "Danger TAB: Consist of ShutDown RasPi and Reboot RasPi -> 'sudo systemctl'".

* ``sudo -n /usr/bin/systemctl poweroff|reboot``: an orderly OS shutdown, no shell, never a
  password prompt. The one-time permission file ``garby-power.sudoers`` (installed by
  ``install_startup.py``) lets the robot account run exactly these two commands.
* ``permitted()`` reads sudo's own listing (``sudo -n -l``) for a password-free root rule
  naming that command, without running anything, so the phone hears "not set up" instead of
  a request that silently did nothing.
* The gate is ``OperatorControl.pi_power_request``: GARBY parked by the controllers' own fresh
  report (since 2026-11-25), or the emergency stop latched and confirmed by them whenever they
  are connected. The motor controllers and the bin sensor board are not restarted;
  ``[OP:<id>:REBOOT]`` remains the coordinated restart of all three.
"""
import os
import re
import subprocess

SYSTEMCTL = "/usr/bin/systemctl"
SERVICE = "garby-bridge.service"
VERBS = {"PI_SHUTDOWN": "poweroff", "PI_REBOOT": "reboot"}
WORDS = {"PI_SHUTDOWN": "shutdown", "PI_REBOOT": "reboot"}
# Long enough for the phone to read "accepted" before the Pi's network goes away.
START_DELAY_S = 2.0
SETUP_HINT = ("the Pi does not let GARBY run sudo systemctl yet. One-time setup on the Pi: "
              "sudo python3 RasPi/install_startup.py")
# Set by the Pi test suite (tests/pi/raspi_path.py): a test that forgets to replace
# subprocess.run must never shut down or reboot the Pi it runs on.
DRY_RUN_ENV = "GARBY_PI_POWER_DRY_RUN"
_REAL_RUN = subprocess.run


def run_power_command(command, **kwargs):
    """Run an OS power command (looked up at call time, so tests can replace it)."""
    run = subprocess.run
    if run is _REAL_RUN and os.environ.get(DRY_RUN_ENV) == "1":
        raise RuntimeError(f"{DRY_RUN_ENV}=1: not run: {' '.join(command)}")
    return run(command, **kwargs)


def permitted(verb, run=None):
    """True when sudo lists ``systemctl <verb>`` as allowed for root without a password.

    Runs nothing: reads ``sudo -n -l``. Asking ``sudo -n -l <command>`` is not enough (found
    on the Pi once the rule was installed, 2026-11-18): with any password-free rule present,
    sudo answers it for everything Ubuntu's ``%sudo ALL`` allows with a password, ``halt``
    included."""
    if verb not in VERBS.values():
        return False
    run = run or subprocess.run
    try:
        result = run(["sudo", "-n", "-l"], capture_output=True, text=True, timeout=5,
                     check=False, env={**os.environ, "LC_ALL": "C"})
    except (OSError, subprocess.SubprocessError):
        return False
    return result.returncode == 0 and nopasswd_allows(result.stdout or "", f"{SYSTEMCTL} {verb}")


_TAG = re.compile(r"([A-Z_]+):\s*(.*)")


def nopasswd_allows(listing, command):
    """Whether a ``sudo -l`` listing has a password-free rule, run as root, for ``command``."""
    rules = False
    for line in listing.splitlines():
        if "may run the following commands" in line:
            rules = True
            continue
        text = line.strip()
        if not rules or not text.startswith("(") or ")" not in text:
            continue
        runas, rest = text[1:].split(")", 1)
        if runas.split(":")[0].strip() not in ("root", "ALL"):
            continue
        nopasswd = False            # a tag holds for the commands after it in the same rule
        for item in rest.split(","):
            item = item.strip()
            match = _TAG.match(item)
            while match:
                tag, item = match.groups()
                if tag == "NOPASSWD":
                    nopasswd = True
                elif tag == "PASSWD":
                    nopasswd = False
                match = _TAG.match(item)
            if nopasswd and item in (command, "ALL"):
                return True
    return False


def power(verb, run=None):
    """``sudo systemctl poweroff|reboot``. Raises RuntimeError when it was not started."""
    if verb not in VERBS.values():
        raise ValueError("Unknown power action")
    result = (run or run_power_command)(["sudo", "-n", SYSTEMCTL, verb], capture_output=True,
                                        text=True, timeout=15, check=False)
    if result.returncode:
        raise RuntimeError((result.stderr.strip() or result.stdout.strip()
                            or f"sudo systemctl {verb} exited {result.returncode}")[:240])


def service_active(run=None, cgroup_path="/proc/self/cgroup"):
    """True only when the boot service is running now, and this process is not part of it."""
    try:
        with open(cgroup_path, encoding="utf-8") as handle:
            if f"/{SERVICE}" in handle.read():
                return False
    except OSError:
        pass
    run = run or subprocess.run
    try:
        result = run([SYSTEMCTL, "is-active", "--quiet", SERVICE], capture_output=True,
                     text=True, timeout=5, check=False)
    except (OSError, subprocess.SubprocessError):
        return False
    return result.returncode == 0


def boot_start(run=None):
    """Whether the boot service starts GARBY at boot: True, False, or None when unknown."""
    run = run or subprocess.run
    try:
        result = run([SYSTEMCTL, "is-enabled", SERVICE], capture_output=True, text=True,
                     timeout=5, check=False)
    except (OSError, subprocess.SubprocessError):
        return None
    state = result.stdout.strip()
    if state in ("enabled", "enabled-runtime"):
        return True
    if state in ("disabled", "not-found", "masked", "masked-runtime") or "No such file" in result.stderr:
        return False
    return None
