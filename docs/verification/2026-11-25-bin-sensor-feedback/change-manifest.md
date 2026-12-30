# Bin sensor feedback — 2026-11-25

## Field evidence

The read-only Firebase check at 14:50:29 Philippine time found a heartbeat
22 seconds old and all three gas values less than 5 seconds old. The weight was
`-1` with `updatedAt=0`, and the executor reported no valid HX711 sample. The level
was `999` with `noEchoAt=0` and had last been written at 14:32:40, near the current
Pi process's startup. The sensor board was reporting over serial, and the Pi's
parts status identified level as the missing channel. Raw bin UART output and
the HX711 electrical signals still need field confirmation. [Firebase read](firebase-read.log)

## Changes

- The Pi waits for a complete sensor line across serial read timeouts. A split
  echo keeps the receipt time of its first fragment for bin confirmation. Splitting
  `ULTRASONIC:999` after the first digit previously allowed a false 9 cm reading.
  A fresh explicit timeout carries `noEchoAt`. A missing reading clears the level
  timestamps in the current and legacy Firebase paths. [Pi runtime](../../../RasPi/final_w_serial.py) ·
  [pySerial 3.5 read semantics](https://pyserial.readthedocs.io/en/latest/shortintro.html#readline)
- The Executor selects the HX711 library's fast-processor clock timing and
  performs the converter reset before polling DOUT in its background worker.
  The library's default reset enters a blocking conversion read. The worker can
  now reach its existing tare retry loop with DOUT quiet at startup. The build
  ID for both changed components is `SENSORS-20261125`. [Executor worker](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp) ·
  [Executor build ID](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.h) ·
  [HX711 0.6.4 implementation](https://github.com/RobTillaart/HX711/blob/0.6.4/HX711.cpp) ·
  [Avia HX711 datasheet](https://www.mouser.com/pdfdocs/HX711datasheet.pdf)
- Pi tests cover fragmented, overlong, stale and unavailable level reports at the
  Firebase boundary. The serial test substitute accepts the real reader's size
  argument. The Executor test and HX711 substitute check the library startup
  options and recovery after missing or saturated samples. [Pi contract tests](../../../tests/pi/test_firebase_contract.py) ·
  [Serial test substitute](../../../tests/pi/test_runtime.py) · [HX711 test substitute](../../../tests/firmware/stubs/Arduino.h) ·
  [Executor test](../../../tests/firmware/test_controller.cpp)
- The architecture, deployment guide and release notes describe the source
  changes and physical checks. [Architecture](../../../SYSTEM_ARCHITECTURE.md) ·
  [Deployment guide](../../../DEPLOYMENT_AND_ACCEPTANCE.md) · [Release notes](../../../RELEASE_NOTES.md) ·
  [Before hashes](before.sha256) · [After hashes](after.sha256)

## Verification

| Check | Result |
| --- | --- |
| `GARBY_PI_POWER_DRY_RUN=1 python3 -B -m unittest discover -s tests/pi -p 'test_firebase_contract.py'` with the original production source | Exit 1 as expected. The original Pi published `9.0` from a fragmented timeout and put a current timestamp on the unavailable level sentinel. [Baseline log](pi-before.log) |
| `g++ -std=c++17 -Werror=volatile -I tests/firmware/stubs -I "$work/host-stubs" tests/firmware/test_controller.cpp -o "$work/test_controller_before"` then run the test on the original Executor | Exit 1 as expected. The original worker called the library with its default timing and startup read. [Baseline log](firmware-before.log) |
| `env -u DISPLAY -u WAYLAND_DISPLAY GARBY_PI_POWER_DRY_RUN=1 GARBY_MOBILE_APP_ROOT="$work/external-android-contract" nice -n 10 python3 -B -m unittest discover -s tests/pi -p 'test_*.py'` | Exit 0. 881 tests discovered, 51 Tk display checks skipped. Two configuration files from Android commit `80a556dd4f6fd20a4e99c403a0c94eb23c26783b` were exported outside the robot tree for the database and device contract check. [Pi suite](pi-host.log) |
| `PYTHONPATH="$HOME/.local/share/garby/python-packages:tests/pi" GARBY_PI_POWER_DRY_RUN=1 /usr/bin/python3 -B -` using `pty.openpty()`, installed pySerial 3.5, production `receiveSerial` and an in-memory Firebase write boundary | Exit 0. The 250 ms read timeout split `ULTRASONIC:999` into `ULTRASONIC:9` and `99\r\n`. The Pi published one explicit no-echo report, then accepted 74.5 cm and a gas reading from the virtual port. [Serial test log](pyserial-pty.log) |
| `python3 -B tools/run_firmware_tests.py` | Exit 0. Both sketches parse as C++11 and the host checks pass, including stopped weight reporting and the production BLE/UART relay. [Firmware suite](firmware-host.log) |
| `python3 -B tools/source_sanity.py .` | Exit 0. [Source sanity](source-sanity.log) |
| `nice -n 12 arduino-cli --config-file "$target/config.yaml" compile --fqbn esp32:esp32:esp32:FlashSize=4M,PSRAM=disabled --jobs 1 --build-path "$target/build" --output-dir "$target/binaries" "$target/MAIN_EXECUTOR_CODE"` | Exit 0. The saved flasher selection identifies an ESP32 Dev Module. The documented 4 MB, PSRAM disabled options match the previous verified build. Arduino CLI 1.5.1, ESP32 core 3.3.11 and Rob Tillaart HX711 0.6.4. [Target build](executor-target.log) |

[External build paths](executor-build-path.txt) · [Executor source hashes](executor-source.sha256) ·
[Executor binary hashes](executor-binaries.sha256)

## Deployment and acceptance

**MCU upload requirement is Executor only.** Upload the entire
`MAIN_EXECUTOR_CODE` sketch and deploy the entire `RasPi/` directory. The
Executor uses the existing `LOAD_CELL:<kg>` and `[PARTS ...]` frames, and the
Pi publishes the same Firebase fields the app consumes. The source is in the Pi
service's working directory. The running Pi still reported `DISPOSAL-20261123`,
so service activation of `SENSORS-20261125` is pending. Upload of this build is pending.
The installed Executor build is unverified. Separately, the live bridge reported
`CENTRE-20261120`, so its earlier `RUNSTART-20261123` update remains pending.

Live Android readings, installed bin sonar output and HX711 timing and calibration
are unverified. The deployment guide covers stationary acceptance with a known
mass and a known bin distance. [Acceptance procedure](../../../DEPLOYMENT_AND_ACCEPTANCE.md#bin-sensor-feedback--2026-11-25)
