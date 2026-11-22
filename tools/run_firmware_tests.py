"""Compile and execute the actual firmware against deterministic host peripherals.

Needs MSVC Build Tools on Windows, or g++/clang++ on Unix. No robot is touched.
"""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent.parent
TESTS = ROOT / "tests" / "firmware"

def main():
    # This Pi is also the robot's computer (2026-11-18): compile at low priority, one at a
    # time, so a running bridge keeps the CPU.
    if hasattr(os, "nice"):
        try:
            os.nice(10)
        except OSError:
            pass
    with tempfile.TemporaryDirectory(prefix="garby-firmware-tests-") as directory:
        build = Path(directory)
        # Thin includes map the firmware's library headers to host substitutes.
        for name in ("ESP32Servo.h", "FastAccelStepper.h", "HardwareSerial.h", "HX711.h", "nvs_flash.h", "esp_bt_main.h", "freertos/FreeRTOS.h", "freertos/queue.h", "freertos/semphr.h", "soc/soc.h", "soc/rtc_cntl_reg.h"):
            path = build / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('#pragma once\n#include "Arduino.h"\n')
        environment = os.environ.copy()
        compiler = os.environ.get("CXX") or shutil.which("g++")
        use_msvc = False
        if os.name == "nt" and not compiler:
            vswhere = Path(os.environ.get("ProgramFiles(x86)", "C:/Program Files (x86)")) / "Microsoft Visual Studio/Installer/vswhere.exe"
            if not vswhere.exists():
                raise SystemExit("Set CXX to a working g++/clang++ compiler, or install MSVC C++ Build Tools")
            installation = subprocess.check_output([str(vswhere), "-latest", "-products", "*", "-requires", "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property", "installationPath"], text=True).strip()
            if not installation:
                raise SystemExit("MSVC C++ Build Tools are required for host firmware tests")
            vcvars = Path(installation) / "VC/Auxiliary/Build/vcvars64.bat"
            batch = build / "compiler-environment.cmd"
            # vcvars64.bat runs vswhere from PATH; without it, it prints "not recognized".
            batch.write_text(f'@echo off\nset "PATH={vswhere.parent};%PATH%"\ncall "{vcvars}" >nul\nif errorlevel 1 exit /b 1\nset\n')
            configured = subprocess.check_output(["cmd", "/d", "/c", str(batch)], text=True)
            for line in configured.splitlines():
                if "=" in line:
                    key, value = line.split("=", 1)
                    environment[key] = value
            compiler = shutil.which("cl.exe", path=environment.get("Path", environment.get("PATH")))
            use_msvc = True
        elif not compiler:
            compiler = shutil.which("g++") or shutil.which("clang++")
        if not compiler:
            raise SystemExit("No host C++ compiler available")
        compiler_path = shutil.which(compiler) or compiler
        environment["PATH"] = str(Path(compiler_path).resolve().parent) + os.pathsep + environment.get("PATH", "")
        # The ESP32 core builds the firmware as C++20, which deprecates ++, -- and
        # compound assignment on volatile objects (-Wvolatile). GCC checks that rule
        # in this C++17 build as well, so make it an error here, before a target build.
        strict = []
        if not use_msvc:
            version = subprocess.run([compiler, "--version"], env=environment, capture_output=True, text=True).stdout
            if "Free Software Foundation" in version:
                strict = ["-Werror=volatile"]
        # The owner's Windows flasher (PlatformIO, ESP32 Arduino 2.x) compiles the same
        # sketches as C++11. A struct with a default member value was then not an
        # aggregate, so the executor's route tables failed there while every C++17/20
        # build passed (2026-11-18). Parse both sketches as C++11 first. Extensions GCC
        # accepts with a warning there are accepted here too, so only errors count.
        # It checks the language only; core 2.x API differences need a target build.
        if not use_msvc:
            sketches = {
                "executor": ["MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp", "MAIN_EXECUTOR_CODE/pointsRun.ino", "MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"],
                "bridge": ["BLE_Receiver-Final/BLE_Receiver-Final.ino"],
            }
            for name, files in sketches.items():
                unit = build / f"cxx11_{name}.cpp"
                unit.write_text('#include "Arduino.h"\n' + "".join(f'#include "{(ROOT / f).as_posix()}"\n' for f in files))
                command = [compiler, "-std=gnu++11", "-fsyntax-only", "-w", "-I", str(TESTS / "stubs"), "-I", str(build), str(unit)]
                result = subprocess.run(command, cwd=build, env=environment, capture_output=True, text=True)
                if result.returncode:
                    print(result.stdout + result.stderr)
                    raise SystemExit(f"The {name} sketch does not compile as C++11 (the Windows flasher's PlatformIO build)")
                print(f"PASS {name} sketch parses as C++11")
        for source in sorted(TESTS.glob("test_*.cpp")):
            executable = build / (source.stem + (".exe" if os.name == "nt" else ""))
            if use_msvc:
                command = [compiler, "/nologo", "/std:c++17", "/EHsc", "/utf-8", "/W3", f"/I{TESTS / 'stubs'}", f"/I{build}", str(source), f"/Fe:{executable}", f"/Fo:{build / (source.stem + '.obj')}"]
            else:
                command = [compiler, "-std=c++17", *strict, "-I", str(TESTS / "stubs"), "-I", str(build), str(source), "-o", str(executable)]
            result = subprocess.run(command, cwd=build, env=environment, capture_output=True, text=True)
            print(result.stdout + result.stderr)
            result.check_returncode()
            # Unoptimised, test_navigation alone needs about 14 s of CPU on a desktop,
            # so a 15 s limit failed whenever anything else was running. A hang still ends.
            result = subprocess.run([str(executable)], env=environment, capture_output=True, text=True, timeout=120)
            print(result.stdout + result.stderr)
            result.check_returncode()
    print("Firmware behavioral checks PASS; hardware timing/electrical acceptance remains required.")

if __name__ == "__main__":
    main()
