# Upgrade

This page installs a new driver release on a car that is already set up. The
car keeps its settings and calibration.

The release's changelog names the steps it needs. Skip the others.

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

1. Build the driver: `racecar build`.
2. If the changelog says the permissions changed, run
   `bash scripts/setup_user_env.sh`.
3. If the changelog says the services changed, run
   `sudo racecar setup dashboards`. Enter the password.
4. Reboot the car: `sudo reboot`. Wait until the car is on the network again.
5. If the changelog names a new student library, run
   `racecar library install`.
6. Run `racecar setup car status`. You should see `[DONE]` on every step.
7. Run `racecar status`. You should see no `[FAIL]` row.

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
