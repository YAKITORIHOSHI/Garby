"""What the Pi's own log says about heat and power (owner, 2026-11-18).

The owner: "the raspi experiencing throttling that cause overheats not working fine the ends
up resetting it everytime". On 2026-11-18 none of it could be checked afterwards: the floor
run was started headless without a log file, and the log only ever said when a throttle flag
changed. So the bridge now writes, every minute, one line with the temperature, the CPU
clock, the fan, the load, the Pi 5's input voltage (when readable) and the throttle state,
and a warning at once when the Pi gets hot (70/75/80/85 C) or the throttle state changes.
After the next reset, the last lines before it say whether it was heat or the supply.

Telemetry only: nothing here changes a motion gate.
"""
import glob
import os
import re
import subprocess

PERIOD_S = 60.0
HOT_BANDS_C = (70.0, 75.0, 80.0, 85.0)
# Below the lowest band by this much before "cooled down" (no flapping at 70.0).
COOL_HYSTERESIS_C = 2.0
THROTTLE_NOW_MASK = 0xF
FAN_GLOB = "/sys/class/hwmon/hwmon*"
CPUFREQ_PATH = "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq"
_VOLTAGE = re.compile(r"=\s*([0-9]+(?:\.[0-9]+)?)\s*V")


def _read(path):
    try:
        with open(path, encoding="ascii", errors="replace") as handle:
            return handle.read().strip()
    except OSError:
        return None


def cpu_frequency_mhz(path=CPUFREQ_PATH):
    raw = _read(path)
    return int(raw) // 1000 if raw and raw.isdigit() else None


def fan_rpm(pattern=FAN_GLOB):
    """The Pi 5 fan's tachometer, or None without a fan sensor."""
    for sensor in sorted(glob.glob(pattern)):
        if _read(os.path.join(sensor, "name")) != "pwmfan":
            continue
        raw = _read(os.path.join(sensor, "fan1_input"))
        return int(raw) if raw and raw.isdigit() else None
    return None


def load_average():
    try:
        return os.getloadavg()[0]
    except (OSError, AttributeError):
        return None


def input_voltage_v(vcio="/dev/vcio", run=None):
    """The Pi 5's 5 V input (PMIC ``EXT5V_V``); None without /dev/vcio access or on a Pi 4."""
    if not os.access(vcio, os.R_OK | os.W_OK):
        return None
    run = run or subprocess.run
    try:
        result = run(["vcgencmd", "pmic_read_adc", "EXT5V_V"], capture_output=True, text=True,
                     timeout=1.0, check=False)
    except (OSError, subprocess.SubprocessError):
        return None
    match = _VOLTAGE.search(result.stdout or "")
    return round(float(match.group(1)), 2) if result.returncode == 0 and match else None


def health_line(temperature_c, frequency_mhz, fan, load, voltage, flags_text):
    parts = [f"{temperature_c:.1f} C" if temperature_c is not None else "temperature unknown",
             f"CPU {frequency_mhz} MHz" if frequency_mhz is not None else "CPU clock unknown",
             f"fan {fan} rpm" if fan is not None else "no fan sensor",
             f"load {load:.2f}" if load is not None else "load unknown",
             f"input {voltage:.2f} V" if voltage is not None else "input voltage unreadable",
             f"throttling: {flags_text}"]
    return ", ".join(parts)


class HealthLogPolicy:
    """When to write a health line: every PERIOD_S, and at once on heat or a new throttle state.

    update() -> None, or (is_warning, reason).
    """

    def __init__(self, period_s=PERIOD_S, bands=HOT_BANDS_C):
        self.period_s = period_s
        self.bands = tuple(sorted(bands))
        self._last_at = None
        self._band = -1          # index of the highest band reached and not yet cooled from
        self._flags = None

    def _band_of(self, temperature_c):
        band = -1
        for index, limit in enumerate(self.bands):
            if temperature_c >= limit:
                band = index
        return band

    def update(self, now, temperature_c, flags):
        reason = None
        warning = False
        if temperature_c is not None:
            band = self._band_of(temperature_c)
            if band > self._band:
                reason, warning = f"Pi hot: {self.bands[band]:.0f} C reached", True
                self._band = band
            elif self._band >= 0:
                if temperature_c < self.bands[0] - COOL_HYSTERESIS_C:
                    reason = "Pi cooled down"
                    self._band = -1
                else:
                    # Cooler but still warm: a band clearly left behind warns again on a new rise.
                    while self._band > 0 and temperature_c < self.bands[self._band] - COOL_HYSTERESIS_C:
                        self._band -= 1
        if flags != self._flags:
            first = self._flags is None and not flags
            self._flags = flags
            if not first:
                now_bits = isinstance(flags, int) and bool(flags & THROTTLE_NOW_MASK)
                reason = reason or ("Pi throttle state changed" if flags is not None
                                    else "Pi throttle state unreadable")
                warning = warning or now_bits
        if reason is None and (self._last_at is None or now - self._last_at >= self.period_s):
            reason = "Pi health"
        if reason is None:
            return None
        self._last_at = now
        return warning, reason
