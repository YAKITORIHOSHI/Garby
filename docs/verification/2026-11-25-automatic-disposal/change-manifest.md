# Automatic disposal triggers — 2026-11-25

At 15:03:52 Philippine time the live Pi requested Release. The route started
at 15:03:59 after the Executor acknowledged a separate manual Start. That
matches the existing emergency-stop recovery rule. The new source restores
automatic gas dispatch from armed idle at Base. Automatic disposal requests use
the same route and motion checks as manual disposal. [Field log excerpt](field-log.txt) ·
[Emergency-stop design reference](https://eur-lex.europa.eu/legal-content/EN/TXT/?uri=CELEX%3A32006L0042)

## Changes

- The Pi records three recent serial samples per sensor. For gas, it applies the
  historical thresholds of 700 in any channel or all of MQ4 400, MQ135 500 and
  MQ137 400. Each qualifying channel needs three samples meeting its threshold
  in the 8 s window. These are the sensor board's reported units. At the GATT
  write, the Pi checks current sample freshness, fresh idle readiness, remembered
  Base and the operator and command gates. It adds `GAS=1` to a qualifying offer.
  [Sensor tracker](../../../RasPi/bridge_core.py) · [Pi writer](../../../RasPi/final_w_serial.py) ·
  [Historical gas rule](../../../artifacts/checks-on-location-2026-11-19/before/MAIN_EXECUTOR_CODE.cpp) ·
  [Calibration background](../../automatic-disposal-2026-11-23.md)
- The Executor can accept confirmed gas, confirmed bin echoes at 40 cm or
  closer, or two local load conversions at 4.00 kg or above. It logs the
  accepted cause and uses the existing asynchronous trip notice. After a
  latched Emergency Stop, Release leaves the robot idle until a deliberate
  Start. Ordinary obstacle holds can resume the accepted route on fresh
  clearance. [Executor](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp) ·
  [Build ID](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.h)
- Pi tests cover both gas branches, exact thresholds, missing or old samples,
  Base eligibility and Emergency Stop at the GATT boundary. Firmware tests
  cover a gas-only offer, malformed inputs, transport through the bridge,
  unchanged clearance evidence, and all three triggers after a confirmed
  Release with fresh path and heading clearance. [Pi sensor tests](../../../tests/pi/test_bridge_core.py) ·
  [Pi GATT tests](../../../tests/pi/test_runtime.py) · [Executor tests](../../../tests/firmware/test_controller.cpp) ·
  [Bridge and Executor integration tests](../../../tests/firmware/test_system.cpp)
- The README, Pi README, architecture, deployment guide and release notes
  document the automatic triggers, installation and checks. [README](../../../README.md) ·
  [Pi README](../../../RasPi/README.md) · [Architecture](../../../SYSTEM_ARCHITECTURE.md) ·
  [Deployment guide](../../../DEPLOYMENT_AND_ACCEPTANCE.md) · [Release notes](../../../RELEASE_NOTES.md) ·
  [Before hashes](before.sha256) · [After hashes](after.sha256)

## Verification

| Check | Result |
| --- | --- |
| `GARBY_PI_POWER_DRY_RUN=1 python3 -B -m unittest discover -s tests/pi -p 'test_runtime.py' -k automatic_gas_disposal -v` against the original runtime | Exit 1 as expected. The original Pi omitted the gas field after three qualifying readings. [Pi baseline](pi-before.log) |
| `nice -n 10 g++ -std=c++17 -Werror=volatile -I tests/firmware/stubs -I "$work/host-stubs" tests/firmware/test_controller.cpp -o "$work/test_controller_before"` then run the test against the original Executor | Exit 1 as expected. The executor lacked a valid gas-only route offer. [Executor baseline](firmware-before.log) |
| `env -u DISPLAY -u WAYLAND_DISPLAY GARBY_PI_POWER_DRY_RUN=1 GARBY_MOBILE_APP_ROOT="$work/external-android-contract" nice -n 10 python3 -B -m unittest discover -s tests/pi -p 'test_*.py'` | Exit 0. 884 discovered, 51 Tk display tests skipped. The database and device contract check used configuration exported from the separate app checkout. [Pi tests](pi-host.log) |
| `python3 -B tools/run_firmware_tests.py` | Exit 0. Both sketches parse as C++11 and all 16 host programs pass. [Firmware host tests](firmware-host.log) |
| `nice -n 10 g++ -std=c++17 -Werror=volatile -I tests/firmware/stubs -I "$work/host-stubs" tests/firmware/test_system.cpp -o "$work/test_system"` then run the integration check | Exit 0 with the final addition verifying all three triggers are held after Release even with normal GO and a fresh heading. [Integration test](system-after.log) |
| `python3 -B tools/source_sanity.py .` | Exit 0. [Source sanity](source-sanity.log) |
| `nice -n 12 arduino-cli --config-file "$target/config.yaml" compile --fqbn esp32:esp32:esp32:FlashSize=4M,PSRAM=disabled --jobs 1 --build-path "$target/build" --output-dir "$target/binaries" "$target/MAIN_EXECUTOR_CODE"` | Exit 0. The saved flasher selection identifies an ESP32 Dev Module. The documented 4 MB and PSRAM options match the prior verified build. Arduino CLI 1.5.1, ESP32 core 3.3.11, HX711 0.6.4. [Executor target build](executor-target.log) |

[External build paths](executor-build-path.txt) · [Executor source hashes](executor-source.sha256) ·
[Executor binary hashes](executor-binaries.sha256)

## Deployment and acceptance

**MCU upload requirement is Executor only.** The BLE bridge relays the
current-session `SENSOR:` frame unchanged. Install the complete
`MAIN_EXECUTOR_CODE` sketch before activating the matching entire `RasPi/`
directory. Both are build `DISPOSAL-20261125` and include the earlier bin
feedback and HX711 fixes. The earlier bridge build `RUNSTART-20261123` was
observed live. The last Pi status still reported `DISPOSAL-20261123` and a
disconnected link with remembered place In transit. The installed Executor
revision is unverified. The new upload and Pi service restart are pending.

Tests used synthetic readings and simulated peripherals. Live sensor validity,
installation acceptance, SMS delivery and physical movement for this build are
unverified. [Deployment and acceptance](../../../DEPLOYMENT_AND_ACCEPTANCE.md#automatic-disposal-triggers--2026-11-25)
