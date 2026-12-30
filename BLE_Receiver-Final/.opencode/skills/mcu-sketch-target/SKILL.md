---
name: mcu-sketch-target
description: "Resolve the selected MCU, framework and serial transport before choosing GPIO, libraries or wiring."
---

# Board, framework and wiring in MCU Flasher

Use the current MCU Flasher GUI when it is available. Otherwise read `.mcu_flasher_build_cache/project_state.json` once,
read-only, for the active project. Report saved values as saved state. If the file or a requested value is
missing, say it is unavailable. If `hardware.board_selected` is false or `hardware.board_name` is null,
say no board is selected. If `hardware.mcu_connected` is false or `hardware.port` is null, say no MCU is
connected. Never infer a target from `platformio.ini`, installed packages, a filename or an older reply.

- `project_language` describes the sketch. `hardware.board_name`, `build_mcu`, `platform` and `fqbn` identify
  the selected target when those fields are present. Confirm the exact board revision or module with the user
  if the selection is too broad for a wiring decision. Use `hardware.port` for the device path and
  `hardware.baud_rate` for Serial Monitor. `hardware.upload_speed` is the transfer rate, when available.
- Use the exact board's pinout and chip, module or board documentation before proposing pins or wiring.
  Check header labels against GPIO numbers, voltage, input-only pins and pull resistors, boot strapping,
  pins reserved for flash or PSRAM, and any ADC and radio restrictions that apply to that exact chip.
  ESP32, ESP32-S2, ESP32-S3 and ESP32-C3 have different pin assignments. A family name alone is insufficient.

## Use the selected target

- Match the selected exact target and its declared `hardware.framework`. Check that each Arduino
  library supports the selected architecture and the API used in the source.
- Choose serial, native USB or a programmer according to the board and the available connection. Let MCU
  Flasher handle upload and reset signaling. An unplugged board can still be compiled for a selected target.

---
*Generated automatically by MCU Flash GUI for MCU Flasher sketch assistants.*
