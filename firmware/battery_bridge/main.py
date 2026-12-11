# Battery bridge for the NodeMCU Amica (ESP8266, MicroPython). See README.md next to this file.
#
# The Jetson's own I2C pins do not read the INA228's answer reliably on the robot, so this
# board talks I2C to the Matek I2C-INA-BM over short wires and passes it on over USB serial.
# One command per line, one answer per line. Numbers are hex.
#
#   ?                 -> KIRO-I2C 1
#   S                 -> OK 45            (addresses that answer)
#   R 45 3f 2         -> OK 22 81         (read 2 bytes from register 0x3f of device 0x45)
#   W 45 02 10 00     -> OK               (write bytes 10 00 to register 0x02)
#   EXIT              -> back to the MicroPython prompt (to update this file)
#
# A failed transfer answers "ERR <reason>". Wiring: D2 (GPIO4) = SDA, D1 (GPIO5) = SCL.
import sys
import micropython
from machine import Pin, SoftI2C

i2c = SoftI2C(scl=Pin(5), sda=Pin(4), freq=100000)


def reply(text):
    sys.stdout.write(text + "\n")


def handle(parts):
    cmd = parts[0].upper()
    if cmd == "?":
        return "KIRO-I2C 1"
    if cmd == "S":
        return "OK " + " ".join("%02x" % a for a in i2c.scan())
    if cmd == "R":
        addr, reg, n = int(parts[1], 16), int(parts[2], 16), int(parts[3], 16)
        data = i2c.readfrom_mem(addr, reg, n)
        return "OK " + " ".join("%02x" % b for b in data)
    if cmd == "W":
        addr, reg = int(parts[1], 16), int(parts[2], 16)
        i2c.writeto_mem(addr, reg, bytes(int(x, 16) for x in parts[3:]))
        return "OK"
    return "ERR unknown command"


# Stray bytes from other programs scanning serial ports must not stop the loop with Ctrl-C.
micropython.kbd_intr(-1)
reply("KIRO-I2C 1")
while True:
    parts = sys.stdin.readline().split()
    if not parts:
        continue
    if parts[0].upper() == "EXIT":
        micropython.kbd_intr(3)
        reply("OK")
        break
    try:
        reply(handle(parts))
    except OSError as exc:
        reply("ERR %s" % exc)
    except Exception as exc:  # bad numbers in a command line
        reply("ERR %s" % exc)
