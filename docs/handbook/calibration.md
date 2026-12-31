# Calibration

Every car in the fleet uses the same ESC program settings and the same ESC
throttle calibration.

Set up the ESC on a new car, after replacing the ESC, and after an ESC
factory reset. Do these in order: the program settings, then the throttle
calibration.

## Contents

- [ESC Program Settings](#esc-program-settings)
- [ESC Throttle Calibration](#esc-throttle-calibration)
- [Sensor Calibration](#sensor-calibration)
- [Dynamics After an ESC Calibration](#dynamics-after-an-esc-calibration)
- [Car Record](#car-record)
- [Speed Constants (Advanced)](#per-car-speed-constants)

## ESC Program Settings

The ESC is a Hobbywing QuicRun 10BL60 G2 Sensored. It stores twelve settings,
called items. Each item holds an option number. The Hobbywing LED Program
Card reads and sets them.

| Item | Setting | Option |
| ---- | ------- | ------ |
| 1 | Running mode | 3 (forward and reverse) |
| 2 | Cutoff voltage | 4 (3.0 V per cell) |
| 3 | Punch | 3 (level 3) |
| 4 | Drag brake force | 5 (40%) |
| 5 | Maximum brake force | 3 (75%) |
| 6 | Maximum reverse force | 2 (50%) |
| 7 | Neutral range | 1 (6%) |
| 8 | Boost timing | 2 (4 degrees) |
| 9 | Turbo timing | 1 (0 degrees) |
| 10 | Turbo delay | 9 (1.0 s) |
| 11 | BEC voltage | 1 (6.0 V) |
| 12 | Motor rotation | 1 (CCW) |

The program card has four buttons:

- ITEM: moves to the next item.
- VALUE: changes the option of the item shown.
- OK: saves the option shown.
- RESET: restores every item to its factory default.

Connect the card:

1. Turn the ESC switch off.
2. Plug the program card into the ESC's fan port with the three-wire cable.
   White is data, red is VCC, and black is ground.
3. Turn the ESC switch on. The ESC enters program mode, and the card's LEDs
   show the item and its option.

Set the items:

1. Press ITEM to step through all twelve items. Write down the option of
   each.
2. Press RESET to restore the factory defaults.
3. For each item in the table, press ITEM until the card shows that item.
4. Press VALUE until the card shows the option in the table.
5. Press OK to save it.
6. Step through all twelve items again with ITEM. Each one matches the
   table.
7. Turn the ESC switch off.
8. Unplug the program card.

A factory reset sets every item back to its default. Maximum reverse force,
for example, goes back to 25%.

## ESC Throttle Calibration

The ESC learns three throttle positions: neutral at 1500 us, full forward at
2000 us, and full reverse at 1000 us. The car cannot drive while the
calibration firmware is on the Teensy.

Setup:

1. Put the car on a stand so all four wheels are off the ground.
2. Plug the Teensy USB cable into the Pi.
3. Connect the car to the internet.
4. Press *Clear Apps* at the top right of the 8080 home page. If it is gray, skip to step 6.
5. Press *Clear all*.
6. Open a terminal on the car.

Get the calibration firmware and its script. If the `racecar-pit-firmware`
folder is already on the car, skip the `git clone` line.

```sh
cd ~
sudo apt install -y teensy-loader-cli
git clone --depth 1 --branch v0.9.2 https://github.com/MITRacecarNeo/racecar-pit-firmware.git
cd ~/racecar-pit-firmware
curl -fLO https://github.com/MITRacecarNeo/racecar-pit-firmware/releases/download/v0.9.2/racecar-pit-firmware-v0.9.2-teensy41-esc-cal.hex
curl -fLO https://github.com/MITRacecarNeo/racecar-pit-firmware/releases/download/v0.9.2/SHA256SUMS
sha256sum --ignore-missing -c SHA256SUMS
```

You should see `racecar-pit-firmware-v0.9.2-teensy41-esc-cal.hex: OK`. If you
do not, download the two files again.

Flash the calibration firmware:

```sh
teensy_loader_cli --mcu=TEENSY41 -w -s -v racecar-pit-firmware-v0.9.2-teensy41-esc-cal.hex
```

Calibrate:

1. Run `python3 scripts/esc_cal.py`.
2. Follow the steps the script prints. It first asks you to put the ESC in
   calibration mode:
   1. Turn the transmitter off.
   2. Turn the ESC switch off.
   3. Press and hold the SET button on the ESC.
   4. Turn the ESC switch on while you hold SET.
   5. Release SET as soon as the ESC LED starts flashing red.
3. The script then holds each position in turn. The LED strip shows it as a
   purple bar: half the strip at neutral, the whole strip at full forward, one
   LED at each end at full reverse.
   1. At neutral, press SET once. The motor beeps once.
   2. At full forward, press SET once. The motor beeps twice.
   3. At full reverse, press SET once. The motor beeps three times.
4. Wait for the script to print "Calibration sent." The ESC plays no startup
   tones, although the script mentions them.
5. Flash the normal firmware: run `racecar setup car firmware`, or the
   [Teensy firmware](installation.md#firmware) step on the Setup page. Do not
   use the `pio` command the script prints.

You should see `Firmware 0.9.2 is running.` The ESC LED is solid red while the
car stands still. It flashes green while the car drives in reverse.

If the script prints "No reply", the calibration firmware is not on the
Teensy. Flash it again.

## Sensor Calibration {#sensor-calibration}

Each car needs its own IMU and magnetometer calibration. The lidar, camera,
odometry, and steering have stock values. Use the stock values, then run the
check. Calibrate the steps that fail. Teleop must be running.

On the Calibration page of the Car Profile app:

1. Open a calibration.
2. Press *Calibrate* and follow the panel.

A tile turns green when its check passes. After a failed check, choose one:

| Button | Result |
| ------ | ------ |
| Repeat the failed runs | Only the part that failed is measured again |
| Check again | The check runs again with the new values |
| Keep the previous values | The values from before the calibration return |
| Use the new values | The new values stay, and the tile reads "Check failed" |

In a terminal:

```sh
racecar calibrate status      # what is calibrated, and when
racecar calibrate             # every step but dynamics, in order
racecar calibrate imu lidar   # chosen steps only
racecar calibrate check       # each calibration against the live sensors
racecar calibrate stock       # use the stock values
racecar calibrate save        # save every value to one file
racecar calibrate load FILE   # load values from a file
```

Each step asks: "Press Enter to run, s to skip, b to go back a step, and q
to stop". Then it prints its own instructions. At the end, accept the teleop
restart and run `racecar calibrate check`.

| Step | Car position | Space |
| ---- | ------------ | ----- |
| `imu` | On a table, then held still in six positions (each side up) | none |
| `mag` | In your hands, away from large metal structures. Turn the car flat, then roll it, then pitch it, a full turn each. | room to turn the car |
| `realsense` | On a table, then held still in six positions | none |
| `lidar` | On the floor. It drives itself forward and back while you hold RB. | 2 m straight, walls or furniture nearby |
| `camera` | On its wheels on a flat floor, camera on | 2 m clear ahead |
| `odom` | On the floor. You drive circles, then straight toward a wall. | 3 by 3 m, a wall 3 to 5 m away |
| `steering` | On the floor, half a meter from the middle of one side, facing across the area. It drives itself forward and back on arcs while you hold RB. | 3 by 3 m, walls or furniture around it |

Connect the controller. Hold RB while the car drives itself. Release RB to stop
it.

### Saved Values {#saved-values}

1. Open the Calibration page and press *All values*.
2. Press *Save on the car*, or press *Download* to keep the file on your
   computer.
3. To load a file, press *Load* beside a saved file, or press *Load from this
   computer*.
4. Compare the file's values with the car's. Clear the box of each step you do
   not want.
5. Press *Load*.
6. Run the check of each loaded step.

IMU and magnetometer values belong to one car. Do not load another car's.

### Calibration Check {#calibration-check}

`racecar calibrate check` compares each stored calibration with the live
sensors. It ends with a table of every value, its limit, and PASS, WARN or
FAIL. Each WARN and FAIL row says what to do.

| Check | Passes when |
| ----- | ----------- |
| `imu` | Gravity within 1% of 9.807 m/s^2, and gyro under 0.01 rad/s with the car still |
| `mag` | The field traces a round circle centered on the turn |
| `realsense` | Gravity within 1%, and gyro under 0.01 rad/s with the car still |
| `lidar` | Lidar yaw within 0.5 deg of the stored value |
| `odom` | Heading within 1% and distance within 2% of the lidar's |
| `camera` | Pitch and roll within 0.5 deg, and height within 5 mm |
| `steering` | Drift at steering 0 under 5 deg/m forward and in reverse, and steering 0.5 within 10% of the stored table |

The Calibration page of Car Profile lists what the last check warned about or
failed on. A WARN does not block driving. A drift in reverse only warns.

### Expected Spread {#expected-spread}

Repeated calibrations of one car differ by about these amounts. If a new value
differs from the old one by less than this, keep either.

| Value | Spread between runs |
| ----- | ------------------- |
| Camera pitch and roll | 0.2 deg |
| Camera height | 1.6 mm |
| Steering curvature from 0.25 outward | 3.5% |
| Steering drift at 0 | 4 to 5 deg/m |
| Steering trim | 0.02 |
| Lidar yaw | 0.15 deg |

If the steering drift is 5 to 10 deg/m, run the check again. If it stays, or if
it is over 10 deg/m, check the servo horn and the steering linkage. Then
calibrate the steering.

## Dynamics After an ESC Calibration

This calibration is optional. It measures the car for the simulator. If the car
uses its own dynamics values, run it again after an ESC throttle calibration:
`racecar calibrate dynamics`.

Setup:

1. Use a clear straight path of about 4 meters with walls or furniture
   nearby.
2. Use a clear area of about 2.3 by 1.6 meters for driving circles.
3. Connect the controller.

Hold RB while the car drives each run. The car stops when you release RB.

## Car Record

The Car Record and ESC steps of the setup ask for these.

| Field | Where to read it | Reference car |
| ----- | ---------------- | ------------- |
| ESC model | ESC label | Hobbywing QuicRun 10BL60 G2 Sensored |
| ESC program settings | Program card, items 1 to 12 | 3,4,3,5,3,2,1,2,1,9,1,1 |
| ESC throttle calibration date | Date of the throttle calibration | 2026-11-02 |
| Motor | Motor label | LCE019 DPM 2845 sensored |
| Pinion | Gear label | L6200, 17T |
| Spur gear | Kit part | LC Racing L6005 slipper spur, 60T, 0.5 module |
| Servo | Servo label | L6094 Batan D135F |
| Boost converter | Board label | Pololu U3V70F9 (9 V, 7 A) |
| Pi regulator | Board label | Pololu D24V90F5 (5 V, 9 A) |
| Battery | Battery label | Gens ace 5000 mAh 2S 7.4 V 60C short-size |
| Idle battery current (optional) | 8080 Current chip, car on a stand, teleop running | 1.93 A at 7.83 V |

## Speed Constants (Advanced) {#per-car-speed-constants}

The Teensy keeps one set of speed-loop constants for the car. A car with no
set of its own uses the fleet values. A new car needs no change here. Read which
set is in use from the firmware info:

```sh
ros2 topic echo --once --full-length /pit/firmware
```

| Key | Meaning |
| --- | ------- |
| `cal.source` | `builtin` for the fleet values, `eeprom` for the car's own set |
| `cal.eeprom` | State of the stored set: `empty`, or why it did not load |
| `cal.crc` | Checksum of the stored set |
| `cal.written` | Date the stored set was saved |
| `pid.*` | The constants in use |

A car that matches the fleet in `racecar calibrate dynamics` keeps the fleet
values.

### Car Refit

`scripts/car_constants.py` changes and stores the constants over the Teensy's
USB port.

1. Park the car. The tool refuses changes while the car moves.
2. Plug the Teensy USB cable into the Pi.
3. Open a terminal on the car in the `~/racecar-pit-firmware` folder. The
   [ESC throttle calibration](#esc-throttle-calibration) downloads it.

| Command | Action |
| ------- | ------ |
| `python3 scripts/car_constants.py get` | Print the values in use and where they came from |
| `python3 scripts/car_constants.py set pid.ff_rev_us=110` | Change values until power-off |
| `python3 scripts/car_constants.py save` | Store the values in use, dated today |
| `python3 scripts/car_constants.py revert` | Go back to the stored values |
| `python3 scripts/car_constants.py erase` | Remove the stored values. The fleet values load at power-on. |
