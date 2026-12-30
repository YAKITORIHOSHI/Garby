# MCU Flasher Project Instructions

## Arduino C++ sketch

- The main sketch is `<folder name>.ino` with one top-level `setup()` and one `loop()`. In a temporary
  Ghost Sketch, keep the existing `.ino` entry point. MCU Flasher aligns its name with the folder on Save.
- Edit related root `.ino`, `.cpp`, `.c`, `.h` and `.hpp` files when needed. Preserve the main entry point
  and keep Arduino libraries compatible with the selected board and framework.
- Edit root text notes when the user asks for them.

## Board and connection

Use the current MCU Flasher GUI when it is available. Otherwise read `.mcu_flasher_build_cache/project_state.json` once,
read-only, for the active project. Report saved values as saved state. If the file or a requested value is
missing, say it is unavailable. If `hardware.board_selected` is false or `hardware.board_name` is null,
say no board is selected. If `hardware.mcu_connected` is false or `hardware.port` is null, say no MCU is
connected. Never infer a target from `platformio.ini`, installed packages, a filename or an older reply.

## Build and diagnose

Select the exact board and framework in **Controls** for **Compile**. **Upload** uses the selected
target's transport and needs the corresponding connection. Use **Build Console** for file and line diagnostics
and upload results. Use **Serial Monitor** for behavior after a successful upload.
The user runs Compile, Upload and Reset in MCU Flasher. Keep assistant work on source edits and diagnosis.

For a reported Compile, Upload or Reset issue, use the latest **Build Console** output or
`.mcu_flasher_build_cache/dbs_notif.json` (read-only). Check that the log is from the current attempt before changing source.
Use `.mcu_flasher_build_cache/.mcu_ai_edits/M-D-YY/sessionN/editN.txt` only when asked to recover or compare an AI edit. Read the
requested copy and leave the backup intact. Never read `.mcu_flasher_build_cache/.mcu_ai_edits/.state`. The user can revert from **AI Changes**.

## Project boundaries

Keep edits at the sketch root. Use project-relative paths. Leave parent and sibling projects alone.
Keep `.mcu_flasher_build_cache/`, `.pio/`, `.venv/`, `.venv-previous-*/`, `.vscode/`, `.clangd/`, `.opencode/`,
`.claude/` and `.agents/` under application or tool ownership. Use only the documented read-only state,
notifications and recovery files when the task needs them.

Use `sketch-workflow` for editing and troubleshooting, `mcu-sketch-target` for board and wiring decisions,
and `serial-monitor-output` for diagnostic output and monitor input.

---
*Generated automatically by MCU Flash GUI for this sketch's coding assistants.*
