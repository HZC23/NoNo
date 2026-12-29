# NoNo firmware

This directory contains the ESP32-S3 firmware. The project is built with PlatformIO using the `freenove_esp32_s3_lite` environment in the repository's `platformio.ini`.

## Main modules

- `NoNo.ino`: hardware initialization and the two FreeRTOS tasks.
- `config.h`: pin assignments, default parameters, states, and controller mappings.
- `robot.h` / `robot.cpp`: robot state and initialization.
- `fonctions_motrices.cpp`: mode dispatch, navigation, and obstacle avoidance.
- `hardware.cpp`: motor, turret, sensor, and bumper hardware operations.
- `comms.cpp`: serial commands, Xbox input, LCD, and telemetry.
- `sensor_task.cpp`: ultrasonic sensor polling.
- `compass.cpp`, `battery_utils.cpp`, `sd_utils.cpp`, `led_fx.cpp`: supporting modules.

## Start here

See the [documentation index](docs/README.md), especially the [developer guide](docs/getting_started/DEVELOPER_GUIDE.md), [architecture](docs/technical/ARCHITECTURE.md), [hardware pinout](docs/technical/hardware.md), and [serial command reference](docs/control/commands.md).

Build and upload instructions are in the repository [README](../README.md).
