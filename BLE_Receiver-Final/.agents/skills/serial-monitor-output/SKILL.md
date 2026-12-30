---
name: serial-monitor-output
description: "Write and troubleshoot sketch output in MCU Flasher Serial Monitor, including baud, line endings and ANSI colors."
---

# Serial Monitor output

## Port, rate and program output

- Use `Serial.begin(rate)` and `Serial.print()` or `Serial.println()` in Arduino C++. After a successful
  upload, MCU Flasher follows the sketch's detected baud. Keep the rate explicit. The monitor supports
  300, 600, 750, 1200, 2400, 4800, 9600, 19200, 31250, 38400, 57600, 74880, 115200, 230400, 250000, 460800, 500000, 921600, 1000000, 2000000.
- On AVR, use `F("message")` for fixed diagnostic text when SRAM is limited.

```cpp
inline void ansiSet(Print &out, uint8_t fg, uint8_t bg) {
  out.print("\033["); out.print(fg); out.print(';'); out.print(bg); out.print('m');
}
// ansiSet(Serial, 97, 44); Serial.print(F("Ready")); Serial.println("\033[0m");
```

## Monitor behavior

- Check the current monitor rate in the GUI or read `.mcu_flasher_build_cache/project_state.json` for `hardware.baud_rate`. The Send control
  adds the selected line ending. Handle that ending in the sketch and keep the main loop responsive.
- The monitor adds timestamps when enabled. `ESC[2J` clears the display when its ANSI clear option is enabled.
- Use ANSI SGR for color when requested. End colored output with `ESC[0m` so the next line starts plain.

| SGR codes | Meaning |
|---|---|
| 0 | Reset formatting |
| 30-37, 90-97 | Normal and bright text |
| 40-47, 100-107 | Normal and bright backgrounds |
| 39, 49 | Default text or background |
| 38;5;n / 48;5;n, 38;2;r;g;b / 48;2;r;g;b | 256-color and truecolor text or background |

---
*Generated automatically by MCU Flash GUI for MCU Flasher sketch assistants.*
