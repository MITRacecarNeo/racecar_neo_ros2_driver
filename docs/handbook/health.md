# Health Checks

Run these checks on a new car after the installation, and when the car does not
work as expected.

## Contents

- [Status Check](#status-check)
- [Still Checks](#parked-checks)
- [Drive Check](#drive-check)
- [Health Run](#health-run)
- [Loose Contact Checks](#loose-contact-checks)
- [Reports](#reports)

## Status Check {#status-check}

`racecar status` takes one reading of every part and prints a row each.

```sh
racecar status
```

Each row starts with a mark:

| Mark | Meaning |
| ---- | ------- |
| `[ OK ]` | The part works. |
| `[WARN]` | The part works. The detail names what to look at. The car can still be used. |
| `[FAIL]` | The part does not work. The detail names the fix. |
| `[SKIP]` | The part was not checked. |

You should see no `[FAIL]` row.

If a row fails, follow its detail. The
[troubleshooting guide](../troubleshooting.md) covers most rows by name.

## Still Checks {#parked-checks}

The still checks test the sensors, calibration, teleop and battery without
moving the car.

1. Put the car on a stand or on a flat floor.
2. Keep your hands off the car.
3. Press *Run still checks* on the Checks page of the Car Profile app. This also
   tests the power supply, the link and the data drive. It takes about 2
   minutes.

Choose a single check to see its last result or to run it alone.

In a terminal:

```sh
racecar check              # calibration, IMU, odometry, lidar, rates, teleop, battery
racecar check --all        # the same, then the power, link and data drive checks
racecar check imu lidar    # only the named checks
```

You should see `RESULT OK` or `RESULT WARN`. The car can map and drive with a
warning.

If a row warns or fails, do what it names. Most rows name a step on the
[Calibration](calibration.md#sensor-calibration) page.

## Drive Check {#drive-check}

The drive check shows whether the odometry and steering values fit this car.
Run it after you choose the stock values, and after you change a wheel, a gear
or a steering part. The car drives straight, then left, then right, and backs up
after each run. It takes about 2 minutes.

1. Clear an area of 3 by 3 meters with walls or furniture around it.
2. Place the car half a meter from the middle of one side, facing across the
   area.
3. Connect the controller.
4. Choose *Drive check* on the Checks page and press *Start drive*, or run
   `racecar check drive`.
5. Hold RB while the car drives. Release RB to stop it.

| Row | Compares | Warns past | Fails past |
| --- | -------- | ---------- | ---------- |
| `odometry distance` | the distance of the straight run with the lidar | 3% | 6% |
| `odometry heading` | the turns with the lidar | 2% | 4% |
| `straight drift` | the path with a straight line | 5 deg per meter | 10 deg per meter |
| `steering left`, `steering right` | the turn with the steering table | 10% | 20% |

You should see `[ OK ]` on every row. The values in use fit this car.

- If a row warns or fails, run the check once more. If it happens again, run the
  calibration it names.
- If a row shows `could not tell`, move the car closer to walls or furniture and
  run the check again.

## Health Run {#health-run}

`racecar health` tests the power supply and the link to the NEO-PIT PCB
for 30 seconds each, then the data drive. Teleop must be running.

1. Put the car on a stand so all four wheels are off the ground.
2. Connect a charged battery.
3. Run `racecar health`.
4. Leave the car still until it finishes.

```sh
racecar health          # power, link, then nvme
racecar health power    # the Pi's 5 V input, throttling, the battery
racecar health link     # the link to the NEO-PIT PCB
racecar health nvme     # the data drive
```

| Check | Fails when | Fix |
| ----- | ---------- | --- |
| `power` | the 5 V input drops under 4.75 V, the Pi slows down to protect itself (throttling), or the battery is under 3.55 V per cell. Warns under 4.85 V. | Charge the battery. Reseat the wires from the 5 V regulator to the Pi. |
| `link` | a gap over 50 ms, a damaged message (CRC failure), a reconnect, or a Teensy reset | Check the cable between the Pi and the PCB. |
| `nvme` | no drive, not mounted, a write that does not read back, or drive errors. A late answer only warns. | See [NVMe data drive](installation.md#nvme). |

You should see `RESULT OK` or `RESULT WARN`. The car can still be used with a
warning.

## Loose Contact Checks {#loose-contact-checks}

Shake finds loose parts. Poke finds loose connectors. Each asks for one movement
at a time. Press Enter to start each movement. Keep the car still for the first
5 seconds.

Choose *Shake* or *Poke* on the Checks page, or run them in a terminal.

Shake:

1. Hold the car in your hands with the wheels off the ground.
2. Run `racecar health shake`.
3. Shake the car along each axis when the step asks: forward and back, side
   to side, up and down.
4. Tap the top deck when the step asks.

Poke:

1. Put the car on a stand.
2. Take off the top deck.
3. Run `racecar health poke`.
4. Press and wiggle each connector the step names, one at a time.

You should see `[ OK ]` on every step.

If a step fails, reseat the connector or part it names and run the check again.
A late answer from the NVMe data drive only warns, in its own row.

## Reports {#reports}

Each run saves a report to `health/<time>/` on the data drive:
`report.md` to read, `report.json` for tools, and `samples.csv` with every
5 V reading. `report.json` names the driver version and the board it ran on.
The guided setup and the Checks page use only reports of this car, made since
its operating system was installed.
