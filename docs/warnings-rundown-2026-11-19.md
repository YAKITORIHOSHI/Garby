# Warnings rundown, Logs Copy/Clear and glass, Controls marble — 2026-11-19

Owner's requests, in order:

1. "Please do a rundown checking for warnings/deprecation and errors and fix them."
2. "Add container for the background of logs, make it white accent liquid glassmorphism.
   Additionally, the control background was different - just like the others, make the default
   was just like the others, the original marble."
3. "Add copy and clear logs on Logs TAB".

Run on the owner's Windows PC (the `Q:` drive is the Pi's share `\\garby-desktop\SharedGarby`).
No upload, no robot command, no service restart, no database write. Checks and hashes:
`artifacts/warnings-rundown-2026-11-19/CHECKS.md`.

## 1. Rundown

| Area | Check | Before | After |
|---|---|---|---|
| Pi + tools Python | every `.py` in `RasPi/`, `tests/`, `tools/` compiled with all warnings | 0 | 0 |
| Pi Python | Pi suite under `-X dev`, `PYTHONWARNINGS=default`, Python 3.12 with the Pi's packages | no Deprecation/Resource/Runtime warning | unchanged |
| Executor | `arduino-cli compile --warnings all` (ESP32, 4M) | 0 in GARBY's code; 5 in libraries | same |
| S3 bridge | `arduino-cli compile --warnings all` (S3 N16R8) | 0 | 0 |
| Host firmware tests | `tools/run_firmware_tests.py` with MSVC `/W3` | 13 distinct warnings + a `vswhere` error line | 0 |
| Android | Gradle `--warning-mode all --rerun-tasks`, Kotlin compile, unit tests, Lint | 0 warnings, Lint "No issues found" | same, with the new code |

What was fixed (MSVC host build only; the ESP-IDF flags carry `-Wno-sign-compare`, so GCC was
quiet about these):

- `HeadingControl.h` (4 places), `SonarSweep.h` (2), `MAIN_EXECUTOR_CODE.cpp` (1): Arduino's
  `DEG_TO_RAD`/`RAD_TO_DEG` are `double`, so the conversion back to `float` was implicit; it is
  now written out as a cast of the whole expression. The executor's machine code is **identical**
  (disassembly of both sketch objects compared, `xtensa-esp32-elf-objdump -d`).
- `BLE_Receiver-Final.ino` (3 places): `idx + strlen(..)` assigned to `int`, and `start <
  body.length()` comparing signed with unsigned; now `(int)(idx + strlen(..))` and
  `(unsigned)start < body.length()`, the same arithmetic written out. A first try,
  `idx + (int)strlen(..)`, changed the S3 code (signed add, registers renamed), so it was
  replaced; the S3 machine code is now **identical** to the baseline.
- Tests: `test_bridge.cpp` used `strcpy` (MSVC C4996), now `memcpy`; five tests'
  `#pragma GCC optimize("O1")` now apply only to GCC (MSVC C4068).
- `tools/run_firmware_tests.py`: Visual Studio's `vcvars64.bat` runs `vswhere` from PATH and
  printed `'vswhere.exe' is not recognized`; the runner now puts the installer folder on PATH.

Whole-image hashes differ from build to build (ESP-IDF stamps the build time and the build
folder into the image), so the comparison is of the compiled sketch code, not the `.bin`.

Left as they are:

- Library warnings in the owner's `Documents/Arduino/libraries`: ESP32Servo (unused `TAG`,
  `val`, `ret`) and FastAccelStepper calling ESP-IDF's deprecated `gpio_iomux_in` (it asks for
  `gpio_iomux_input`). Not GARBY source; changing or upgrading a motor library would need a
  bench test of the steppers, so that is the owner's decision.
- 14 of 738 Pi tests fail on Windows only: they need Linux (`pwd`, `/proc`, `os.openpty`, the
  `video` group, BlueZ `hciN` adapter names, `/dev/tty*` paths through `realpath`, a bash
  launcher) or measure Tk text width with Windows fonts. The last Pi run (`CHECKS.md` of
  `status-logs-2026-11-19`) passed all of them on Linux; no Pi code was changed here.

## 2. Logs glass, Controls marble (app)

- Logs: the lines sit in a white-accent liquid-glass container (dark smoked body for contrast,
  white frost, bright white rim and inner rim, a fixed specular highlight and soft white glow;
  reduced-effects phones drop the highlight and glow). The filters stay above it, the note
  about the 200 lines below it.
- Controls now uses the shared `GlassScaffold` with the same `Backdrop.Vivid` marble as the
  other tabs; its red/rose panels and commands are unchanged.

## 3. Copy and Clear (app)

- Copy: the lines on screen (after the filter), plain text, oldest first.
- Clear: phone-side only. It records the Pi run (`launcher.startedAt`) and the newest line
  number and hides lines up to it; new lines keep appearing, and "N earlier lines cleared on
  this phone · Show" undoes it. The Pi alone writes the log slots, and nothing is written for
  Copy or Clear. A Pi restart numbers lines from 1 again, so an old clear then hides nothing.

## Upload and deployment

- **MCU upload requirement for this task: None.** Both sketches changed in source only; the
  compiled machine code of each is identical to the baseline. Earlier firmware still awaiting
  upload is unchanged by this task: executor `STATUS-20261119` (with `PARKTURN-20261118`).
- Pi: nothing to deploy (only `tools/` and `tests/` changed on the robot side).
- App: a new APK carries the Logs and Controls changes. Nothing has been seen on a phone yet.
