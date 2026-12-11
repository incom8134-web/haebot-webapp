# Battery

The Battery page (`web/battery.html`), the header on every page and the dashboard card show
the battery voltage and an estimated percent. Nothing here moves the robot.

## Where the numbers come from

The servos run straight from the battery, and every servo reports the voltage it gets.

```
Battery -> servos (each reports its supply voltage) -> servo boards -> USB -> Jetson
```

1. Every second health round (about every 6 s) runs `robot_server/servo_probe.py`. It reads
   each servo's voltage register and changes nothing. A board that a program is using at
   that moment (for example the wheels while driving) is skipped.
2. `motor_volts()` takes the median of all servo voltages. Servos at about 0 V (no power)
   are left out, so one wrong servo cannot move the result.
3. The percent is the rested-voltage table for the pack, read straight off.

| Field | Meaning |
|---|---|
| Voltage | Battery voltage (median of the servos) |
| Cell voltage | Voltage divided by the number of cells |
| Percent | Estimate from the cell voltage |
| Reading age | Seconds since the servos were last read. After 30 minutes the reading is not shown |

Below 20% the gauge says **Charge soon** and the header icon turns to the low colour.

Limits: there is no current, power, time left, health or cycle count. Driving pulls the
voltage down for a moment, so the percent is most accurate when the robot is still.

## The pack

A Volton 12 V 45 Ah lithium-ion pack with LG cells, 3 in series: 12.6 V full,
about 10.5 V nearly empty. These are the defaults. To change them, set these in
`/etc/kiro-webapp.env` (with `sudo`) and restart the service:

```bash
KIRO_BATT_CHEMISTRY=li-ion    # lipo, li-ion or lifepo4
KIRO_BATT_CELLS=3
KIRO_BATT_CAPACITY_AH=45
```

| Voltage (3-cell Li-ion) | About |
|---|---|
| 12.6 V | 100% |
| 11.4 V | 50% |
| 11.0 V | 20% (Charge soon) |
| 10.2 V | 5% |

## API

`GET /api/battery` needs the login cookie: `source` (`motors`, `mock` or `unavailable`),
`voltage_v`, `cell_voltage_v`, `percent`, `cells`, `chemistry`, `capacity_ah`, `age_s`,
`updated_at`. The header gets `{percent, voltage_v, source}` inside the robot snapshot.

In mock mode (`./run.sh`, PIN 0000) the source is `mock`: a pack near 76% that wanders a little.

## History

On 10-11 Dec 2026 a Matek I2C-INA-BM power monitor (TI INA228) was tried on the Jetson's I2C
pins and through a NodeMCU. Its chip did not answer while the battery was connected, so it
was removed and the servo voltage is used instead.
