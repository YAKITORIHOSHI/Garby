# Automatic disposal verification — 2026-11-23

The working tree is a shared source directory. The before and after hashes
identify the files changed in this task. [Before hashes](before.sha256) ·
[After hashes](after.sha256)

## Changes

| Files | Change |
| --- | --- |
| [Pi sensor tracker](../../../RasPi/bridge_core.py), [Pi runtime](../../../RasPi/final_w_serial.py) | Confirm three distinct bin echoes and assemble the automatic disposal offer with current eligibility and evidence inside the GATT writer lock. Log the executor's acceptance reason in headless and GUI operation. |
| [Executor entry point](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino), [executor implementation](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp), [executor tunables](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.h) | Use a one-poll Base offer for the normal outbound route. Confirm bin level or load independently. Keep operator stop and deliberate rearm. Use raw HX711 tare and a median, reject saturation, and keep converter I/O in its worker. |
| [Pi tracker tests](../../../tests/pi/test_bridge_core.py), [Pi runtime tests](../../../tests/pi/test_runtime.py) | Exercise echo freshness, GATT delays, Base eligibility and operator stop. |
| [Executor tests](../../../tests/firmware/test_controller.cpp), [HX711 stub](../../../tests/firmware/stubs/Arduino.h), [controller integration tests](../../../tests/firmware/test_system.cpp) | Reproduce the 4.00 kg comparison and exercise raw conversion, bin thresholds, lost heading/link, legacy gas frames, stop/release and the route passing through the existing bridge. |
| [README](../../../README.md), [Pi README](../../../RasPi/README.md), [architecture](../../../SYSTEM_ARCHITECTURE.md), [deployment](../../../DEPLOYMENT_AND_ACCEPTANCE.md), [release notes](../../../RELEASE_NOTES.md), [investigation](../../automatic-disposal-2026-11-23.md) | Document the actual trigger behavior, gas research and physical scale acceptance. |

## Checks

| Command or environment | Result |
| --- | --- |
| `g++ -std=c++17 -Werror=volatile -I tests/firmware/stubs -I "$work/host-stubs" tests/firmware/test_controller.cpp -o "$work/test_controller-before"`, then the controller test | Exit 1 on the original executor. The exact 4.00 kg check and 40 cm bin start failed. [Baseline](firmware-before.log) |
| `env -u DISPLAY -u WAYLAND_DISPLAY PYTHONPATH="$work/python" GARBY_PI_POWER_DRY_RUN=1 python3 -B -m unittest discover -s tests/pi -p 'test_*.py'` | Exit 0. 878 tests discovered, 52 skipped including Tk display checks and the optional app cross-check. NumPy 2.5.5 was installed in an external directory. The first attempt lacked NumPy and used the local desktop, where Tk layout checks failed. [Pi test log](pi-host.log) |
| `python3 -B tools/run_firmware_tests.py` | Exit 0. The two sketches parse as C++11 and all 16 host executables pass. The integration fixture supplies the new Pi offer and actual readiness handshake. [Firmware test log](firmware-host.log) |
| `python3 -B tools/source_sanity.py .` | Exit 0. [Source sanity](source-sanity.log) |
| `arduino-cli --config-file "$work/arduino/config.yaml" compile --fqbn esp32:esp32:esp32:FlashSize=4M,PSRAM=disabled --jobs 2 --build-path "$work/arduino/build" --output-dir "$work/arduino/binaries" "$work/arduino/MAIN_EXECUTOR_CODE"` | Exit 0, Arduino CLI 1.5.1, ESP32 core 3.3.11, ESP32Servo 3.2.1, FastAccelStepper 1.2.7 and Rob Tillaart HX711 0.6.4. Saved Flasher selection identifies the ESP32 Dev Module. Flash and PSRAM options follow the documented board configuration. [Target build](executor-target.log) |
| Same target with `--build-property compiler.cpp.extra_flags=-DGARBY_LOAD_CELL_DIAGNOSTICS=1`, using `build-diagnostics` and `binaries-diagnostics` | Exit 0. Raw count logging compiles for the same ESP32 target. [Diagnostics build](executor-diagnostics-target.log) |

The ESP32 build uses an external copy of the original sketch layout. Both
target configurations use the same source. [Build paths](executor-build-path.txt) ·
[Executor source hashes](executor-source.sha256) ·
[Binary hashes](executor-binaries.sha256) ·
[Diagnostics binary hashes](executor-diagnostics-binaries.sha256)

## Deployment and acceptance

**This change requires the whole Executor sketch and Pi folder.** The BLE
bridge's current-session SENSOR mailbox forwards the line unchanged and its
notification path forwards the acceptance reason. The end-to-end host test
uses that production bridge code. The preceding Pi/executor
`SENSORS-20261123` source is included. Installed identity for the earlier
bridge `RUNSTART-20261123` build remains unverified.

Source and software verification are complete. Upload, Pi deployment and
physical acceptance are pending. The saved Flasher state identifies a board
selection only. The 2.6 kg and 1.4 kg bags still need settled raw readings on the
installed bin to determine whether load transfer or converter range explains
a persistent deficit. Gas calibration, floor motion and braking remain
hardware checks.
