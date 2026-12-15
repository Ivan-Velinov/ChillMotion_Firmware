# Archived C++17 Standalone MCU Firmware

This directory contains an archived, standalone C++17 stepper/kinematics firmware
prototype (`chillmotion_prober.ino`, `config.h`, `kinematics.h`, `motion_controller.*`,
and host test harness `test_firmware.cpp`).

**Status:** Archived — the active ChillMotion Prober hardware runs **GRBL 1.1**
on Arduino Uno + CNC Shield v3 controlled by the Python `chillmotion` package and
PySide6 desktop GUI.

To compile and run the archived host-side C++17 verification suite manually:

```bash
c++ -std=c++17 -O2 -Wall -Wextra -Werror \
  archive/mcu_firmware/motion_controller.cpp \
  archive/mcu_firmware/test_firmware.cpp \
  -o /tmp/test_chillmotion_mcu && /tmp/test_chillmotion_mcu
```
