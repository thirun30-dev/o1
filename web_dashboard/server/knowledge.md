# Optimus AMR reference

## Overview
Optimus is a differential-drive autonomous mobile robot for indoor warehouse transport.
Computer: Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy. Body 600 x 400 x 300 mm with a storage
container on top and four corner casters. Software speed limits: 0.5 m/s and 1.0 rad/s.

## Motors and motor driver
Two ZLTECH hub motors with 131 mm wheels, 265 mm apart, direct drive (gear ratio 1.0).
Driver: ZLAC8015D dual-channel, RS-485 Modbus RTU through a USB adapter at 115200 baud,
slave ID 1. Command ceiling 350 RPM. Encoder counts per wheel revolution: 16427.
Motor not turning: check driver power, the hardware stop button, A+/B- wiring, the serial
device path in real_hardware.xacro and membership of the dialout group. A wheel turning
backwards: change left_motor_inverted / right_motor_inverted. CRC or timeout errors: add a
120 ohm termination resistor and check cable length.

## LiDAR
RPLIDAR A1M8 on top of the body at the front, USB (CP2102), topic /scan at about 10 Hz.
No /scan: check the USB cable and serial port in config/lidar.yaml. Error 80008002 after a
fast restart is normal; the launch file waits 10 s before starting the driver.

## IMU
MPU9250 on the Raspberry Pi 5 I2C pins: VCC pin 1 (3.3 V, never 5 V), GND pin 6, SCL pin 5,
SDA pin 3, address 0x68. Topics /imu/data_raw (about 50 Hz) and /imu/mag. Keep the robot
still for about 2 s at start so the gyro bias can be measured. Check with i2cdetect -y 1.

## Sensor hub, ToF, E-stop sense
Optional Arduino Nano over USB with four VL53L0X time-of-flight sensors (front, rear, left,
right, range about 0.03 to 1.2 m), E-stop button sense and a battery voltage divider
(270k / 10k). Without the hub the battery value from the robot software is simulated, and
the app hides it.

## Battery and power
25.6 V nominal, 15 Ah, 20 A BMS. The Pi 5 is powered through a step-down converter to 5 V
rated 5 A whose input range covers the full battery voltage. Undervoltage causes random USB
serial drop-outs and resets; check vcgencmd get_throttled (should be 0x0).

## Safety
The hardware stop button cuts motor power and is the real safety device. The app's E-STOP
is software only. Lift the drive wheels off the ground for first power-up and motor tests.

## Using the app
Connect: enter the Pi address and the access code printed by the app server, then press
Ready. Mapping: start mapping, drive slowly around, save the map with a name. Localize:
choose the map, start localization, then drag on the map where the robot is and the way it
faces (2D pose estimate); Nav2 starts automatically. Navigate: save waypoints, tap a goal
or a waypoint. Testing: run the motor and sensor checks.

## Start-up
On the Pi: ros2 launch optimus_bot bringup.launch.py, then start the app server with
scripts/start_app.sh. Maps and waypoints are stored in ~/optimus_data.
