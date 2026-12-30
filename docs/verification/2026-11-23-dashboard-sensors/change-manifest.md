# Dashboard sensor reporting verification

## Changed files

- [Executor implementation](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp) reports fresh smoothed weight from the UART poll and publishes the unavailable value when the sample expires.
- [Executor entry point](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino) keeps the idle threshold confirmation and uses the shared smoothing formula.
- [Executor header](../../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.h) defines that formula and identifies build `SENSORS-20261123`.
- [Pi runtime](../../../RasPi/final_w_serial.py) refreshes steady weight on the same five-second interval as bin level and gas readings.
- [Executor tests](../../../tests/firmware/test_controller.cpp) cover reporting under emergency stop, expiry, valid zero recovery and rate limiting.
- [Controller integration tests](../../../tests/firmware/test_system.cpp) check weight notifications through the bridge during a blocked route and during travel.
- [Firebase contract tests](../../../tests/pi/test_firebase_contract.py) exercise weight freshness, bin level and all three gas readings through running and stopped states.
- [System architecture](../../../SYSTEM_ARCHITECTURE.md), [release notes](../../../RELEASE_NOTES.md) and [deployment guide](../../../DEPLOYMENT_AND_ACCEPTANCE.md) describe the reporting and deployment.

The changed files are recorded in [before.sha256](before.sha256) and [after.sha256](after.sha256).

## Software checks

| Check | Result | Log |
| --- | --- | --- |
| `python3 -B tools/run_firmware_tests.py` on the original firmware with the new regression | Exit 1. Weight reports were absent during emergency stop. | [firmware-before.log](firmware-before.log) |
| `GARBY_PI_POWER_DRY_RUN=1 python3 -B -m unittest discover -s tests/pi -p test_firebase_contract.py -k dashboard` on the original Pi runtime | Exit 1. The five-second weight refresh assertions failed. Bin and gas reporting passed. | [pi-before.log](pi-before.log) |
| `python3 -B tools/run_firmware_tests.py` | Exit 0. Firmware host checks passed, including the actual UART relay through the bridge sketch. | [firmware-host.log](firmware-host.log) |
| `GARBY_PI_POWER_DRY_RUN=1 python3 -B -m unittest discover -s tests/pi -p 'test_*.py' -v` | Exit 0. 875 tests, 51 skipped for lack of a Tk display and one skipped for lack of a separate Android checkout. | [pi-host.log](pi-host.log) |
| `python3 -B tools/source_sanity.py .` | Exit 0. Structural checks passed. | [source-sanity.log](source-sanity.log) |
| Arduino CLI 1.5.1, ESP32 core 3.3.11, executor target | Exit 0. ESP32 Dev Module, 4 MB, PSRAM disabled, as documented in the deployment guide. | [executor-target.log](executor-target.log) |

The compile used the path in [executor-build-path.txt](executor-build-path.txt) as
`garby_build_dir` and the repository root as the working directory. The saved flasher
state reported no board selected and no controller connected. The build used the
documented board configuration.

```bash
ARDUINO_BUILD_CACHE_PATH="$garby_build_dir/cache" ARDUINO_UPDATER_ENABLE_NOTIFICATION=false \
  nice -n 10 arduino-cli compile --jobs 1 --fqbn esp32:esp32:esp32:FlashSize=4M,PSRAM=disabled \
  --build-path "$garby_build_dir/build" --output-dir "$garby_build_dir/firmware" MAIN_EXECUTOR_CODE
```

The compiled executor binary contains build ID `SENSORS-20261123`. See [executor source hashes](executor-source.sha256)
and [binary and ELF hashes](executor-binaries.sha256).

## Deployment

**MCU upload requirement is Executor only.** Upload the whole `MAIN_EXECUTOR_CODE`
sketch and deploy the whole `RasPi/` directory. The existing bridge relays the same
`LOAD_CELL` frame. Firmware upload, Pi deployment and live dashboard acceptance were
outside these software checks.
