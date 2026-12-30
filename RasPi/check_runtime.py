"""Read-only preflight on the Raspberry Pi after sourcing ROS and its driver overlay.

It fails only on what the Pi itself must have: Python packages, the YDLIDAR ROS package, the
BLE UUIDs and device settings. The LiDAR, the sensor board and Bluetooth power are WAIT lines
(owner, 2026-11-18: the boot service "only checks for the RasPi" itself): the running bridge
keeps looking for each of them, so the boot service starts without them and the phone can
reach the Pi. ``--require-devices`` makes them failures again for a bench check.
"""
import argparse
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys

from ble_support import SERVICE_UUID, WRITE_CHAR_UUID, NOTIFY_CHAR_UUID, configured_uuid
import clock_state
import power_watch
from port_detection import LIDAR, SENSOR, PortDetector
from runtime_support import SingleInstanceGuard
from firebase_support import resolve_firebase_credentials

def check_python_dependencies():
    """Report required imports without contacting hardware or cloud services."""
    missing = []
    for package in ("rclpy", "sensor_msgs", "serial", "bleak", "numpy"):
        available = importlib.util.find_spec(package) is not None
        print(f"{'PASS' if available else 'FAIL'} Python dependency: {package}")
        if not available:
            missing.append(package)
    return missing

# Set by main(): what a missing peripheral prints, WAIT (default) or FAIL (--require-devices).
_ABSENT = "WAIT"
_LOOKING = "; the bridge keeps looking for it"


def _detect_serial_devices(lidar, sensor):
    """Listen for any device without an explicit port. Never transmits."""
    if lidar and sensor:
        return []
    try:
        # Reading a port the running bridge owns would steal or corrupt its data.
        with SingleInstanceGuard():
            detector=PortDetector(
                lidar_baud=int(os.environ.get("GARBY_LIDAR_BAUDRATE","115200")),
                sensor_baud=int(os.environ.get("GARBY_SENSOR_SERIAL_BAUD","9600")))
            found_lidar=lidar or detector.find(LIDAR,exclude=(sensor,))
            found_sensor=sensor or detector.find(SENSOR,exclude=(lidar,))
    except RuntimeError:
        print("UNVERIFIED serial device detection: a bridge is running and owns the ports")
        return []
    missing=[]
    for name, found, hint in (("LiDAR",found_lidar,"check its USB cable and power"),
                              ("Sensor board",found_sensor,"check its cable and power")):
        print(f"{'PASS' if found else _ABSENT} {name}: "
              f"{'found on ' + found if found else 'no serial port is sending its data; ' + hint}"
              f"{'' if found else _LOOKING}")
        if not found: missing.append(name)
    if not found_sensor and not any(os.path.exists(path) for path in ("/dev/ttyAMA0","/dev/serial0")):
        print("ADVISE GPIO UART is off: a sensor board wired to GPIO14/15 cannot be seen until "
              "dtparam=uart0=on is added to /boot/firmware/config.txt and the Pi reboots")
    return missing


def check_power_and_clock():
    """Advisory only (2026-11-27): the shared USB limit, USB trips this boot, the clock."""
    supply = power_watch.read_supply()
    if power_watch.usb_limit_ma(supply) == power_watch.USB_LIMIT_REDUCED_MA:
        print(f"ADVISE {power_watch.supply_text(supply)}. With the LiDAR and the sensor board "
              f"(gas heaters) both on USB this limit tripped at power-up and at LiDAR starts "
              f"(Nov 23-27). {power_watch.FIX_ADVICE}")
    trips = max(power_watch.over_current_counts().values(), default=0)
    if trips:
        print(f"ADVISE the USB power limit tripped {trips} time(s) since the Pi started; every "
              f"USB device lost power then. {power_watch.FIX_ADVICE}")
    if clock_state.network_time_set() is False:
        print("ADVISE the network time is not set yet (the Pi has no clock battery): phone "
              "requests other than the emergency stop wait for it")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-firebase",action="store_true")
    parser.add_argument("--require-devices",action="store_true",
                        help="fail, rather than wait, when the LiDAR, sensor board or "
                             "Bluetooth adapter is not there yet")
    args=parser.parse_args()
    global _ABSENT, _LOOKING
    _ABSENT, _LOOKING = (("FAIL", "") if args.require_devices
                         else ("WAIT", "; the bridge keeps looking for it"))
    failures=[]
    waiting=[]  # Peripherals the running bridge finds by itself.
    for key, default in (("GARBY_BLE_SERVICE_UUID", SERVICE_UUID),
                         ("GARBY_BLE_WRITE_CHAR_UUID", WRITE_CHAR_UUID),
                         ("GARBY_BLE_NOTIFY_CHAR_UUID", NOTIFY_CHAR_UUID)):
        try:
            configured_uuid(key, default)
            print(f"PASS BLE UUID configuration: {key}")
        except ValueError:
            print(f"FAIL malformed BLE UUID: {key}")
            failures.append(key)
    if sys.platform == "linux":
        adapter = os.environ.get("GARBY_BLE_ADAPTER", "hci0").strip() or "hci0"
        if shutil.which("busctl"):
            try:
                result = subprocess.run(
                    ["busctl", "get-property", "org.bluez", f"/org/bluez/{adapter}",
                     "org.bluez.Adapter1", "Powered"], capture_output=True,
                    text=True, timeout=5)
                powered = result.returncode == 0 and result.stdout.strip() == "b true"
                if powered:
                    print(f"PASS powered BlueZ adapter: {adapter}")
                else:
                    print(f"{_ABSENT} Bluetooth adapter {adapter} is not powered yet "
                          f"(run RasPi/check_ble.py for details){_LOOKING}")
                    waiting.append("Bluetooth adapter")
            except (OSError, subprocess.TimeoutExpired) as error:
                print(f"{_ABSENT} Bluetooth adapter check: {error}{_LOOKING}")
                waiting.append("Bluetooth adapter")
        else:
            print("UNVERIFIED BlueZ adapter: busctl unavailable; run RasPi/check_ble.py")
    if sys.platform == "linux":
        # Both are advisory: neither blocks a run, but each hides a field failure.
        supervision_set = False
        try:
            supervision_set = any(line.strip().startswith("ConnectionSupervisionTimeout=")
                                  for line in Path("/etc/bluetooth/main.conf").read_text().splitlines())
        except OSError:
            pass
        if not supervision_set:
            print("ADVISE BlueZ uses a 420 ms supervision timeout until the bridge updates it; "
                  "see BLE_CONNECTION_GUIDE.md")
        if not os.access("/dev/vcio", os.R_OK | os.W_OK):
            print("ADVISE no /dev/vcio access: throttling is unreadable, only undervoltage is "
                  "logged; add this user to the video group")
        check_power_and_clock()
    failures.extend(check_python_dependencies())
    ros=shutil.which("ros2")
    try:
        available=bool(ros) and subprocess.run([ros,"pkg","prefix","ydlidar_ros2_driver"],capture_output=True,timeout=10).returncode==0
    except (OSError, subprocess.TimeoutExpired):
        available=False
    print(f"{'PASS' if available else 'FAIL'} YDLIDAR ROS package")
    if not available: failures.append("YDLIDAR overlay")
    lidar=os.environ.get("GARBY_LIDAR_PORT"); sensor=os.environ.get("GARBY_SENSOR_SERIAL_PORT")
    for key, value in (("GARBY_LIDAR_PORT",lidar),("GARBY_SENSOR_SERIAL_PORT",sensor)):
        if value and not Path(value).exists():
            # Not plugged in yet: the bridge waits for this path to appear.
            print(f"{_ABSENT} {key}: explicit device {value} is not there yet{_LOOKING}")
            waiting.append(key)
        elif value:
            available=os.access(value,os.R_OK|os.W_OK)
            print(f"{'PASS' if available else 'FAIL'} {key}: explicit device {value}"
                  f"{'' if available else ' cannot be opened by this user (dialout group?)'}")
            if not available: failures.append(key)
    if lidar and sensor and os.path.realpath(lidar)==os.path.realpath(sensor):
        print("FAIL LiDAR and sensor board cannot share one serial port")
        failures.append("serial port collision")
    waiting.extend(_detect_serial_devices(lidar, sensor))
    try:
        resolve_firebase_credentials()
        firebase=importlib.util.find_spec("firebase_admin") is not None
    except (OSError, ValueError) as error:
        print(f"UNAVAILABLE Firebase credentials: {error}")
        firebase=False
    print(f"{'PASS' if firebase else 'DISABLED'} Firebase SDK and credential-file configuration")
    if args.require_firebase and not firebase: failures.append("Firebase")
    if args.require_devices: failures.extend(waiting)
    if failures: raise SystemExit("Preflight failed: " + ", ".join(failures))
    if waiting:
        print("Runtime prerequisites PASS; not connected yet: " + ", ".join(waiting) +
              ". GARBY starts and finds them when they are plugged in and powered; "
              "without scans nothing moves.")
    else:
        print("Runtime prerequisites PASS.")
    print("Wheels-lifted acceptance is still required.")

if __name__=="__main__": main()
