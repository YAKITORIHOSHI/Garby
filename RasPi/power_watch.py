"""The Pi's supply and its shared USB power limit, in GARBY's own log (2026-11-27).

The owner: "investigate and do an optimization for the preparation and startup for each one of
every components for safety measures. If I miss something such as logging or any cause of the
power pull just do it for me". The kernel journal held 7,472 USB over-current lines from
Nov 23 to Nov 27 that GARBY's log never mentioned. Each trip flagged all four USB ports at
once: the Pi 5 has one current limit for every USB port together (600 mA, or 1.6 A from a
5 V/5 A USB-PD supply). Trips came with the weaker supply and both the LiDAR and the sensor
board (its gas sensors' heaters) on USB, at power-up and at every LiDAR driver start, and the
driver restart then tripped it again, 3-4 times per boot (docs/startup-safety-2026-11-27.md).

Read without root, every few seconds:

* what the firmware negotiated at power-up (``/proc/device-tree/chosen/power``): ``max_current``
  5000 mA is a 5 V/5 A USB-PD supply and the 1.6 A USB limit; anything less is 600 mA unless
  ``usb_max_current_enable=1`` forces 1.6 A (a weak supply then sags instead of tripping);
* every USB port's over-current counter, which the kernel increments on each trip
  (``/sys/bus/usb/devices/usb*/*/usb*-port*/over_current_count``).

Telemetry only: nothing here changes a motion gate. The LiDAR supervisor only waits longer
before it starts the driver again after a trip.
"""
import glob
import logging
import os
import threading
import time

SUPPLY_DIR = "/proc/device-tree/chosen/power"
OVER_CURRENT_GLOB = "/sys/bus/usb/devices/usb*/*/usb*-port*/over_current_count"
FULL_SUPPLY_MA = 5000          # a 5 V/5 A USB-PD supply: the USB ports may draw 1.6 A together
USB_LIMIT_FULL_MA = 1600
USB_LIMIT_REDUCED_MA = 600

# After a trip the LiDAR driver waits this long before it starts again, doubling with each
# trip in TRIP_MEMORY_S, up to the cap. Before 2026-11-27 it restarted after 2 s, and every
# restart tripped the limit again.
TRIP_COOLDOWN_S = 30.0
TRIP_COOLDOWN_MAX_S = 120.0
TRIP_MEMORY_S = 600.0

FIX_ADVICE = ("Give the LiDAR and the sensor board (its gas sensor heaters) their own 5 V "
              "supply with a common ground, or power the Pi from a 5 V/5 A USB-PD supply")


def _read_u32(path):
    """One big-endian 32-bit device-tree cell, or None."""
    try:
        with open(path, "rb") as handle:
            raw = handle.read(4)
    except OSError:
        return None
    return int.from_bytes(raw, "big") if len(raw) == 4 else None


def read_supply(base=SUPPLY_DIR):
    """What the Pi 5's firmware negotiated with its supply, or None (not a Pi 5)."""
    max_current = _read_u32(os.path.join(base, "max_current"))
    if max_current is None:
        return None
    flags = {name: _read_u32(os.path.join(base, name))
             for name in ("usb_max_current_enable", "usb_over_current_detected", "power_reset")}
    return {"max_current_ma": max_current,
            "usb_max_current_enable": bool(flags["usb_max_current_enable"]),
            "usb_over_current_detected": bool(flags["usb_over_current_detected"]),
            "power_reset": flags["power_reset"] or 0}


def usb_limit_ma(supply):
    """The current all USB ports share, in mA, or None when unknown."""
    if not supply:
        return None
    if supply["max_current_ma"] >= FULL_SUPPLY_MA or supply["usb_max_current_enable"]:
        return USB_LIMIT_FULL_MA
    return USB_LIMIT_REDUCED_MA


def supply_text(supply, voltage_v=None):
    """One line for the start of the log."""
    measured = f", input {voltage_v:.2f} V" if voltage_v is not None else ""
    if not supply:
        return "Pi supply: not reported by the firmware (not a Pi 5?)" + measured
    limit = usb_limit_ma(supply)
    if supply["max_current_ma"] >= FULL_SUPPLY_MA:
        kind = "a 5 V/5 A USB-PD supply"
    elif supply["usb_max_current_enable"]:
        kind = (f"a {supply['max_current_ma']} mA supply with usb_max_current_enable=1 "
                "(USB devices can pull its voltage down)")
    else:
        kind = f"a {supply['max_current_ma']} mA supply (no 5 V/5 A USB-PD)"
    return (f"Pi supply: {kind}{measured}; all USB ports together may draw "
            f"{limit / 1000:.1f} A")


def over_current_counts(pattern=OVER_CURRENT_GLOB):
    """{port name: trips counted by the kernel since boot} for every USB port."""
    counts = {}
    for path in sorted(glob.glob(pattern)):
        try:
            with open(path, "r", encoding="ascii") as handle:
                counts[os.path.basename(os.path.dirname(path))] = int(handle.read().strip())
        except (OSError, ValueError):
            continue
    return counts


class UsbTripWatch:
    """Notices USB over-current trips. Thread-safe: the health loop and the LiDAR supervisor
    both poll it, and whichever sees a new trip first logs it once."""

    def __init__(self, log=None, counts=over_current_counts, clock=time.monotonic,
                 limit_ma=None):
        self._log = log or logging.getLogger("combined_app")
        self._counts = counts
        self._clock = clock
        self._lock = threading.Lock()
        self._baseline = None
        self._events = []          # monotonic times of the trips seen by this process
        self.trips = 0
        self.limit_ma = limit_ma

    def poll(self):
        """Read the counters. Returns the ports that tripped since the last poll (often all)."""
        current = self._counts()
        with self._lock:
            if self._baseline is None:
                # Trips before GARBY started (power-up) are the kernel's; this reports new ones.
                self._baseline = dict(current)
                return []
            tripped = sorted(port for port, count in current.items()
                             if count > self._baseline.get(port, count))
            # A port that reappeared with a lower count (hub re-registered) starts again.
            self._baseline = dict(current)
            if not tripped:
                return []
            now = self._clock()
            self._events = [at for at in self._events if now - at <= TRIP_MEMORY_S] + [now]
            self.trips += 1
            recent, trips = len(self._events), self.trips
        limit = (f" ({self.limit_ma / 1000:.1f} A on this supply)" if self.limit_ma else "")
        self._log.warning(
            "USB power limit tripped (over-current on %s; %d since GARBY started, %d in the last "
            "%d min): every USB device lost power for a moment, the LiDAR and the sensor board "
            "included. The Pi's USB ports share one current limit%s. %s.",
            ", ".join(tripped), trips, recent, TRIP_MEMORY_S // 60, limit, FIX_ADVICE)
        return tripped

    def last_trip_at(self):
        with self._lock:
            return self._events[-1] if self._events else None

    def tripped_since(self, since):
        """True when a trip was seen at or after `since` (monotonic)."""
        last = self.last_trip_at()
        return last is not None and last >= since

    def cooldown_s(self):
        """How long the LiDAR driver should wait after the latest trip before it starts again."""
        now = self._clock()
        with self._lock:
            recent = sum(1 for at in self._events if now - at <= TRIP_MEMORY_S)
        if not recent:
            return 0.0
        return min(TRIP_COOLDOWN_S * (2 ** (recent - 1)), TRIP_COOLDOWN_MAX_S)
