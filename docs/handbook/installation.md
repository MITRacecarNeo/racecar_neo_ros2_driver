# Installation

This page sets up a new car, from a blank SD card to a saved car profile.
You need a second computer with an SD card reader, and a charged battery.

## Contents

- [Operating System](#os-image)
- [Driver Install](#driver-install)
- [Hardware Fitting](#hardware-fitting)
- [Guided Car Setup](#car-setup)

## Operating System {#os-image}

The car runs Ubuntu Desktop 24.04 LTS (64-bit) on a Raspberry Pi 5. The driver
does not run on older Ubuntu versions.

1. Install Raspberry Pi Imager on the second computer.
2. Put the SD card into the second computer.
3. In Imager, choose Raspberry Pi 5 as the device.
4. Choose *Other general-purpose OS*, then *Ubuntu*, then *Ubuntu Desktop
   24.04 LTS (64-bit)*.
5. Choose the SD card as the storage.
6. Open the OS customization settings.
7. Set the hostname to `racecar-neo`.
8. Set the username to `racecar`. The driver needs this exact name.
9. Set a password.
10. Enter your lab's WiFi network name and password.
11. Turn on SSH with password login.
12. Write the card.
13. Put the SD card into the Pi.
14. Connect the battery and turn on the power switch.

If the Pi shows a setup screen on first boot, connect a monitor, keyboard
and mouse. Enter the same user name, password and WiFi network there.

Find the car's address in your router's device list. Or run `ip neigh` on
a computer on the same network. Log in from the second computer:

```sh
ssh racecar@<address>
```

## Driver Install {#driver-install}

Run every command on the car, as the `racecar` user.

Let system updates restart services without asking.

```sh
sudo apt update && sudo apt -y install needrestart git
sudo sed -i "s/^#\$nrconf{restart} =.*/\$nrconf{restart} = 'a';/" /etc/needrestart/needrestart.conf
sudo sed -i "s/^#\$nrconf{kernelhints} =.*/\$nrconf{kernelhints} = -1;/" /etc/needrestart/needrestart.conf
```

Upgrade the system. This takes 8 to 15 minutes.

```sh
sudo apt -y full-upgrade
```

Restart the car:

```sh
sudo reboot
```

Log in again over SSH. Clone the driver and run the setup:

```sh
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/MITRacecarNeo/racecar_neo_ros2_driver.git
bash racecar_neo_ros2_driver/scripts/setup_all.sh
```

The setup asks for the password once, then runs for about 18 minutes. Do
not run it with `sudo`. It is safe to run again.

You should see `Reboot now: sudo reboot`. Continue with
[Hardware Fitting](#hardware-fitting), which shuts the Pi down.

If the setup stops at a part, fix the problem it names. Then run the command it
prints to continue from there.

## Hardware Fitting {#hardware-fitting}

1. Shut down the Pi: `sudo poweroff`.
2. Turn off the power switch.
3. Unplug the battery.
4. Connect the NEO-PIT PCB to the Pi. The ESC, the steering servo and the dot
   matrix connect to it. The LSM9DS1 IMU is on the board.
5. Connect the RealSense camera to a blue USB 3 port.
6. Connect the lidar.
7. Fit the Coral Edge TPU M.2 card.
8. Fit the NVMe drive.
9. Plug in the ALFA WiFi dongle. The car's access point runs on it.
10. Plug in the controller's USB receiver.
11. Fit the RTC backup cell on the Pi, if the car has one.
12. Connect the battery.
13. Turn on the power switch.

Log in again over SSH.

## Guided Car Setup {#car-setup}

The Setup page of the Car Profile app has 13 steps. Open
`http://<address>/profile/setup` in a browser, with the car's lab WiFi address.

- Press *Continue* to open the next open step, or choose any step.
- If a step asks for the password, type the `racecar` user's password.

`racecar setup car` runs the same steps in a terminal:

```sh
racecar setup car             # the checklist, then the next open step
racecar setup car status      # the checklist only
racecar setup car STEP        # run one step again
racecar setup car done STEP   # mark a step done by hand
```

In a terminal, each step asks: "Press Enter to run or confirm a step, d to mark
done, s to skip, and q to stop". A step that is already done shows `[DONE]`.
You can stop at any point and continue later.

Connect over the lab WiFi, or use the car's own screen. The Access Point step
can disconnect the car's access point and Ethernet port.

The Tools, Dashboards and Autonomy apps on the 8080 home page stay locked until
every step is done.

### Hardware Connection Check {#hardware}

The step checks that every device answers: the NEO-PIT PCB, the lidar, the
camera, the controller, the Coral card and the WiFi dongle.

You should see the step marked done.

If the step names a missing device:

1. Shut down the car.
2. Turn off the power switch.
3. Check the cable of each missing device.
4. If the controller is missing, unplug its receiver and plug it back in.
5. Turn on the power switch and run the step again.

### NVMe Data Drive {#nvme}

The NVMe drive stores the car's recordings, maps and reports.

- A blank drive is formatted.
- A drive set up on this or another car keeps its data.
- A drive with other data must be erased. Copy what you need from it first.
  Then check *Erase everything on this drive*. In a terminal, type the drive's
  serial number instead.

The step also offers to copy the data on the SD card to the drive. The SD card
keeps its copy.

You should see `/mnt/nvme/data` beside the step. The Reboot step applies it.

If the step says `no drive found`, reseat the drive:

1. Shut down the car.
2. Turn off the power switch.
3. Unplug the battery.
4. Reseat the drive and its cable.

If the step stops partway, run it again. It continues with the same drive.

### Car Identity {#identity}

The step asks for three things:

- The car name.
- A nickname, optional. The pages show it beside the hostname.
- The car number, from 0 to 54. Each car in the fleet has its own number.

It sets the hostname to `racecar-neo-<number>`. The new hostname applies
after the Reboot step.

You should see the name, the number and the hostname beside the step.

### Access Point {#access_point}

The car makes its own WiFi network, named `racecar-neo-<number>`, on the ALFA
dongle. The Ethernet port gets the address `192.168.52.(200 + number)`.

You should see `racecar-neo-<number>` beside the step.

If the step says `not running`, check the dongle. Then run the step again.

### Reboot {#reboot}

The new hostname and the NVMe drive need one reboot.

On the Setup page, press *Reboot*. Wait until the page opens again.

In a terminal:

1. Run `sudo reboot`.
2. Log in again: `ssh racecar@<address>`.
3. Run `racecar setup car`.

You should see the step marked done.

### Teensy Firmware {#firmware}

The step installs the firmware this driver needs on the NEO-PIT PCB.

1. Connect the car to the internet.
2. Connect the Teensy USB cable to the Pi.
3. Run the step. It downloads and flashes the firmware, with up to three
   tries.

You should see `Firmware 0.9.2 is running.`

- If the step says `no version read`, restart teleop:
  `racecar service restart teleop`.
- If the download fails, connect the car to the internet.
- If the flash fails, check the Teensy USB cable.

### Student Library and Camera Firmware {#extras}

The step installs the student library and labs if they are missing. It
updates the camera firmware if it is older than the version this driver needs.
A newer version stays. It also downloads the 3D car model that Car Profile shows.

You should see the step marked done.

If the library install fails, connect the car to the internet. Then run the
step again.

The camera firmware file is not part of the driver. If the step says "firmware
image not found", run `racecar setup realsense --help`. It shows the commands
that download the file. Then run the step again.

If Car Profile shows "No car model on this car.", run `racecar setup model`.

### ESC Setup {#esc}

1. Set the [ESC program settings](calibration.md#esc-program-settings).
2. Do the [ESC throttle calibration](calibration.md#esc-throttle-calibration).
3. Enter the ESC model, the program settings and the calibration date.

You should see "recorded" and the calibration date beside the step. The step
only records these values. It does not check the ESC.

### Car Geometry {#measurements}

The step shows the stock positions of the lidar, the camera and the IMU.
Keep them for a car built to the fleet design. If your car differs, enter
your own measurements in millimeters. Measure from the floor and from the
center of the rear axle.

### Car Record {#record}

The step asks for the labels of the car's parts: the motor, the gears, the
servo, the regulators and the battery. The fleet parts are the defaults. In a
terminal, press Enter to keep a default.

The idle battery current is optional. Put the car on a stand. Read the
current from the Current chip on the 8080 home page.

You should see the step marked done when every other field is filled.

### Car Calibration {#calibration}

The lidar, camera mount, odometry, steering and vehicle dynamics have stock
values, measured on the reference car. Calibrate the LSM9DS1 IMU, the
magnetometer and the D435i IMU on every car.

1. Press *Use stock values*. In a terminal, press Enter at the question.
2. Calibrate the LSM9DS1 IMU, the magnetometer and the D435i IMU. Follow
   the [Sensor Calibration](calibration.md#sensor-calibration) section.
3. Run the [Drive Check](health.md#drive-check). It shows whether the stock
   values fit this car.

To calibrate everything on this car instead, skip the first step. This takes
up to 30 minutes. The vehicle dynamics calibration is optional.

You should see the calibrations on stock values beside the step.

### Hardware Health Check {#health}

The step runs `racecar health`. See [Health Run](health.md#health-run).

You should see "passed" with a date. The step reads the newest power, link and
data drive results.

### Profile Backup {#finish}

The step saves the car profile to the data drive. To restore it after an SD
card swap, run `racecar profile import FILE`.

You should see "All steps completed." on the Setup page. The terminal shows
`Setup complete.`
