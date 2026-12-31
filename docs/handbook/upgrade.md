# Upgrade

This page installs a new driver release on a car that is already set up. The
car keeps its settings and calibration.

If the release's changelog names other steps, do those too.

## Before the Upgrade {#upgrade-before}

1. Connect the car to a WiFi network with internet.
2. Put the car on a stand, or park it.
3. Save the car profile: `racecar profile export ~/profile-backup.tar.gz`.

## Upgrade Steps {#upgrade-steps}

Get the release. Replace `vX.Y.Z` with the release tag:

```sh
cd ~/ros2_ws/src/racecar_neo_ros2_driver
git fetch --tags
git checkout vX.Y.Z
```

Then:

1. Run `bash scripts/setup_all.sh`. Enter the password. It installs what the
   release needs and builds the driver. Settings and calibration stay.
2. Reboot the car: `sudo reboot`. Wait until the car is on the network again.
3. Run `racecar setup car status`. You should see `[DONE]` on every step.
4. Run `racecar status`. You should see no `[FAIL]` row.
5. If the Car page of Car Profile shows "No car model on this car.", run
   `racecar setup model`.

If a step shows `[OPEN]`, run `racecar setup car` to finish it.

## Firmware Upgrade {#upgrade-firmware}

If the release needs new Teensy firmware, the `firmware` step shows `[OPEN]`.
Flash it with the [Teensy firmware](installation.md#firmware) step.

## Rollback {#upgrade-back}

1. Check out the previous tag: `git checkout vX.Y.Z`.
2. Run `racecar build`.
3. Reboot the car: `sudo reboot`.
4. If a setting is missing, restore the profile:
   `racecar profile import ~/profile-backup.tar.gz`.
