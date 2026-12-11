# Battery monitor

The Matek I2C-INA-BM board on the Jetson is a TI INA228. The Battery page
(`web/battery.html`, header on the control page, the dashboard and Studio)
shows what that chip measures, plus three estimates the chip does not provide.

Nothing here moves the robot.

## What the chip measures

| Field | Meaning |
|---|---|
| Bus voltage | Pack voltage, 0–85 V |
| Current | Signed. Positive is discharge when IN+ faces the battery |
| Power | Voltage times the size of the current |
| Energy | Watt-hours counted since the board last powered on |
| Charge | Amp-hours counted since the board last powered on |
| Temperature | The chip itself, not the cells |
| Alerts | Limit and overflow flags from the chip |

Shunt on this board: 0.0002 ohm. Full-scale current: 204.8 A, which is 40.96 mV
across the shunt, so the reader uses the finer ADC range (ADCRANGE = 1).

`CURRENT_LSB = 204.8 / 2^19`. `SHUNT_CAL = 13107.2e6 × CURRENT_LSB × 0.0002 × 4`
which is 4096 for this board.

The board needs 4–9 V on its 5 V pin. On the Jetson 40-pin header:

| Board | Jetson pin |
|---|---|
| 5 V | 2 or 4 |
| Ground | 6 |
| SCL | 5 |
| SDA | 3 |

**Pin 1 is at the end of the header next to the Ethernet port**, on the row along
the board edge (odd pins 1, 3, 5 on the edge row, even pins 2, 4, 6 on the row
toward the fan). Counted from the other end the wires land on pins 35-40, where
there is no 5 V: the board stays dark and nothing answers.

Pins 3 and 5 are `/dev/i2c-7` on this Jetson (400 kHz). Pins 27 (SDA) and 28 (SCL)
are `/dev/i2c-1` (100 kHz, slower and more forgiving with long jumper wires). The
address jumpers are 69 (default, 0x45), 68 (0x44) or 65 (0x41). The reader tries
the configured bus and address first, then bus 7 and bus 1 with all three
addresses, so a moved jumper or the other header pins need no setting. The red light on the
board shows it has power.

Check by hand (read only, nothing moves). The board shows up as `45` (or `44`, `41`):

```bash
i2cdetect -y -r 7
```

## Percent from the motors' voltage (11 Dec 2026)

While the power monitor gives no reading, the page uses the supply voltage the servos
report: they run straight from the battery. Every second health round runs
`servo_probe.py` (read only), and the median of all servo voltages is the battery
voltage. The percent is the rested-voltage table for the pack, read straight off.
`source` is `motors` and `age_s` says how old the reading is.

| Limit | Why |
|---|---|
| Voltage and percent only | No current, power, time left, health or cycles |
| Lower while driving | The voltage sags under load; check it when the robot is still |
| Not read while a program uses the boards | A busy port is skipped; the last reading stays, with its age, for 30 minutes |

Below 20% the gauge says **Charge soon** and the header icon turns to the low colour.
For this pack about 10.5 V is nearly empty and 12.6 V is full.

## NodeMCU bridge and the lidar rule (11 Dec 2026)

On the robot the chip did not answer the Jetson's header pins once the battery was
connected (it answered once with the battery unplugged). A NodeMCU Amica now sits next to
the board as a second reader over USB: wiring and loading in
`firmware/battery_bridge/README.md`. It did not answer the NodeMCU either with the battery
connected, so the board itself is suspect. The server does not read the bridge yet.

The NodeMCU uses a CP2102 USB chip, like the lidar's adapter, and the lidar maker's udev
rule named every CP2102 `/dev/rplidar`. The fixed rule gives the lidar `/dev/rplidar` and
the NodeMCU `/dev/kiro_battery`. Install it once (run by the user):

```bash
sudo cp ~/Desktop/kiro-webapp/deploy/rplidar.rules /etc/udev/rules.d/rplidar.rules
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## What the page estimates

The chip has no state of charge, no health and no cycle count. The page says
**Estimated** on health and cycles.

| Estimate | How |
|---|---|
| Percent | Starts from the cell voltage. Once the current stays near zero (default 0.15 A for 20 s), the percent is replaced by a rested-voltage table for LiPo, Li-ion or LiFePO4. Between those quiet moments it follows the chip's charge register. |
| Time remaining | Amp-hours left (or amp-hours to full, while charging) at the present current. Blank when the current is near zero. |
| Health | Learned full capacity divided by the capacity you configured, after a quiet-to-quiet swing of at least 30 points and 0.5 Ah in the same direction. Blank until that happens. 80% and above is shown as good in the header, 60% as fair, below that as poor. |
| Cycles | Amp-hours discharged, divided by the capacity you configured. One cycle is one full capacity of discharge, added up, not one plug-in. |

A power loss on the board zeros its energy and charge registers. A large step
backwards is ignored so it does not look like a sudden charge. The cycle count
and the learned capacity are kept in a JSON file:

| Mode | File |
|---|---|
| Robot | `~/.config/kiro-webapp/battery_state.json` |
| Mock (`./run.sh`) | `~/.config/kiro-webapp/battery_state_mock.json` |

`KIRO_BATT_STATE` overrides both. `KIRO_BATT_CYCLE_LIFE` (the maker's cycle
life) is stored in that file. It is not a measurement and it is not shown as one.

The pack defaults are the robot's pack since 11 Dec 2026: a Volton 12 V 45 Ah
lithium-ion pack with LG cells (3 cells in series, 12.6 V full). Lithium-ion, 3 cells,
45 Ah. The env vars below override them.

## Settings

```bash
KIRO_BATT_I2C_BUS=7
KIRO_BATT_I2C_ADDR=69          # or 0x45, 68, 65
KIRO_BATT_CHEMISTRY=lipo       # lipo, li-ion, lifepo4
KIRO_BATT_CELLS=4
KIRO_BATT_CAPACITY_AH=10
KIRO_BATT_CYCLE_LIFE=500       # optional, maker's number
KIRO_BATT_SHUNT_OHM=0.0002     # leave this on the Matek board
KIRO_BATT_MAX_A=204.8
```

The reader uses `smbus2` (in `requirements.txt`). If that package is missing, or
no INA228 answers, the page says **Not connected**, gives the reason under the
gauge, and the header percent stays unknown. It tries again every second, so it
goes live by itself once the board answers.

```bash
.venv/bin/pip install -r requirements.txt
```

The process also needs permission to open the I2C device. On the Jetson that
is a one-time step you run yourself:

```bash
sudo usermod -aG i2c $USER
```

Log out and back in after that. The server does not run `sudo`.

## API

`GET /api/battery` needs the same login cookie as the other APIs. `source` is
`ina228`, `mock` or `unavailable`. While unavailable, `problem` says why:

| `problem` | Meaning |
|---|---|
| `starting` | First read not done yet |
| `no_smbus2` | The `smbus2` package is missing |
| `no_bus` | `/dev/i2c-<bus>` does not exist |
| `no_permission` | The server user is not in the `i2c` group |
| `no_answer` | Nothing answers at 0x45, 0x44 or 0x41: power or wiring |
| `not_ina228` | Something answers, but it is not an INA228 |

`i2c_bus` and `i2c_addr` are the bus and the address in use.

The header on every page still receives only `{percent, charging, health, source}`
inside the robot snapshot. `health` there is the word good, fair, poor or
unknown. The full numbers are on the Battery page.

In mock mode (`./run.sh`, PIN 0000) the source is `mock`: a sample pack near
76% that wanders, so the chart and the gauge can be checked with no board fitted.
