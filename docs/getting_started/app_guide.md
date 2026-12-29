# Serial and app communication

The robot uses USB serial at **115200 baud**. Commands end with a carriage return or newline and are documented in the [serial command reference](../control/commands.md). That reference reflects the command parser currently implemented in `comms.cpp`.

The firmware periodically writes one JSON telemetry object per line. Its fields are `state`, `heading`, `distance`, `distanceLaser`, `battery`, and `speedTarget`.

The companion Android app is maintained in a [separate repository](https://github.com/HZC23/Nono_Controller). Its available controls may differ from the firmware serial commands.
