# NodeMCU battery bridge

A NodeMCU Amica (ESP8266) next to the Matek I2C-INA-BM reads it over I2C and passes the
registers to the Jetson over USB serial (115200 baud, commands in `main.py`).

| Matek board | NodeMCU Amica |
|---|---|
| 5V | Vin |
| G | GND |
| SDA | D2 |
| SCL | D1 |

USB cable from the NodeMCU to the Jetson. It shows up as `/dev/kiro_battery` once
`deploy/rplidar.rules` is installed (see `docs/BATTERY.md`).

## Load it (from the Jetson)

```bash
python3 -m venv /tmp/flash && /tmp/flash/bin/pip install esptool mpremote
/tmp/flash/bin/esptool --port /dev/ttyUSB0 erase-flash
/tmp/flash/bin/esptool --port /dev/ttyUSB0 --baud 460800 write-flash --flash-size=detect 0 ESP8266_GENERIC-<date>-v<version>.bin
/tmp/flash/bin/mpremote connect /dev/ttyUSB0 fs cp main.py :main.py + reset
```

The firmware file is the ESP8266_GENERIC build from https://micropython.org/download/ESP8266_GENERIC/
(v1.29.0 was used on 11 Dec 2026).

To change `main.py` later, send `EXIT` first (the program ignores Ctrl-C so stray bytes cannot
stop it), then run the `mpremote ... fs cp` line again.
