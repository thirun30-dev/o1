# Sensor hub: Arduino Nano + 4 × VL53L0X + MPU9250

> IMU wired straight to a Raspberry Pi instead of the Nano? See [PI_IMU.md](PI_IMU.md).

The sensor hub is an Arduino Nano that reads the low-level sensors and streams them to the robot computer over USB serial:

| Sensor | Purpose | ROS 2 topic |
|---|---|---|
| 4 × VL53L0X time-of-flight (front, rear, left, right) | Close and low obstacles around the body that the LiDAR misses | `/tof/front` `/tof/rear` `/tof/left` `/tof/right` (`sensor_msgs/Range`, 20 Hz) |
| MPU9250 IMU (AK8963 magnetometer) | Tilt, yaw rate, bumps | `/imu/data_raw` (`sensor_msgs/Imu`, 50 Hz), `/imu/mag` |
| E-stop auxiliary contact | Tells the software the hardware stop was pressed | `/amr/estop_button` (`std_msgs/Bool`) |
| Battery voltage divider | Real pack voltage instead of the simulated one | `/amr/sensor_hub/battery` → `/amr/battery_state` |

| Part | Location |
|---|---|
| Firmware | `optimus_ws/firmware/optimus_sensor_hub/optimus_sensor_hub.ino` |
| ROS 2 bridge | `optimus_bot/scripts/sensor_hub_node.py` (node `/optimus_sensor_hub`) |
| Parameters | `optimus_bot/config/sensor_hub.yaml` |
| Sensor frames | `optimus_bot/description/sensors/sensor_hub.xacro` |
| Costmap | `tof_layer` (`nav2_costmap_2d::RangeSensorLayer`) in `config/nav2.yaml` |
| Tests | `optimus_bot/test/test_sensor_hub.py` |

The ZLAC8015D motor driver stays on its own RS485 adapter; the Nano does not drive the motors.

> **Safety:** the ToF costmap layer helps Nav2 steer around obstacles; it is not a safety-rated stop. The hardware stop button that cuts motor power remains the safety device. Keep it within reach.

---

## Wiring

```
                         Arduino Nano (5 V logic)
                ┌──────────────────────────────────────────┐
   USB ─────────┤ USB (to robot computer, power + data)    │
                │                                          │
                │ 5V ──────────────┬─────────────┬─────────┼──► VIN of every VL53L0X + MPU9250 board
                │ GND ─────────────┴─────────────┴─────────┼──► GND of every board, pack negative
                │                                          │
                │ A4 (SDA) ──┐                             │
                │ A5 (SCL) ──┤ 4-ch BSS138 level shifter   │──► SDA/SCL bus at 3.3 V (all 5 sensors)
                │            └─ LV = 3.3 V, HV = 5 V       │
                │                                          │
                │ D4 ───────────────────────────────────── │──► XSHUT  ToF FRONT
                │ D5 ───────────────────────────────────── │──► XSHUT  ToF REAR
                │ D6 ───────────────────────────────────── │──► XSHUT  ToF LEFT
                │ D7 ───────────────────────────────────── │──► XSHUT  ToF RIGHT
                │                                          │
                │ D2 ──── E-stop NC auxiliary contact ──── │──► GND
                │                                          │
                │ A0 ──┬── 10 kΩ ── GND                    │
                │      ├── 100 nF ── GND                   │
                │      └── 270 kΩ ── battery + (after fuse)│
                │                                          │
                │ D13  on-board LED: heartbeat             │
                └──────────────────────────────────────────┘
```

| Nano pin | Connects to | Notes |
|---|---|---|
| 5V | VIN of all sensor breakouts | GY-530/Pololu VL53L0X and GY-9250 boards have their own 2.8/3.3 V regulators. Total draw is about 100 mA. Do not power the sensors from the Nano's 3V3 pin; on CH340 clones it can only supply a few mA. |
| GND | all sensor GNDs, **battery negative** | The battery divider needs a common ground with the Nano. |
| A4 / A5 | SDA / SCL through a level shifter | The sensor boards pull the bus up to 2.8–3.3 V, below the ATmega328P's guaranteed logic HIGH (3.5 V). Without a shifter it often works on the bench and fails once the motors add noise. Pololu VL53L0X carriers include a shifter; GY-530 and GY-9250 boards usually do not. |
| D4–D7 | XSHUT of front, rear, left, right ToF | The firmware only pulls XSHUT low or releases it, so it never drives 5 V into the sensor. The breakout's pull-up raises XSHUT. If your board has no XSHUT pull-up, add 10 kΩ to the **sensor's** VDD, not to 5 V. |
| D2 | E-stop auxiliary contact (normally closed) to GND | Uses the internal pull-up. Pressed = contact opens = HIGH. A broken wire also reads as pressed, so it fails safe. Add an NC contact block to the stop button; do not tap the motor power circuit. |
| A0 | Battery divider 270 kΩ / 10 kΩ + 100 nF | 29.2 V (full 8S LiFePO4) → 1.04 V at the pin against the 1.1 V internal reference. Take the pack voltage after the main fuse. |

**Bus:** all five sensors share one I2C bus at 400 kHz. At boot the firmware wakes the ToF sensors one at a time and moves them from the shared 0x29 to 0x30–0x33. The MPU9250 is at 0x68 (AD0 low) and its magnetometer at 0x0C. Keep I2C wires short (under 30 cm per branch) and twist SDA and SCL with GND. If you see I2C errors with long runs, set `I2C_CLOCK` to 100000 in the firmware.

### Mounting

* **ToF sensors** face straight out from the middle of each body side. Each VL53L0X sees a 25° cone. If it is mounted low, the floor enters the cone and shows up as a phantom obstacle. Keep the beam at least `1.2 m × tan(12.5°) ≈ 0.27 m` above the floor, or tilt the sensor up slightly. You can also lower `tof_max_range`. Keep the cover window clean and out of direct sunlight.
* **IMU**: mount it flat and rigid, with its X arrow toward the robot front. Keep it away from the hub motors: their magnets disturb the magnetometer, so `/imu/mag` needs calibration before you use it for heading.
* Measure both mountings and update `description/sensors/sensor_hub.xacro`. All values there are placeholders marked `CALIBRATION_REQUIRED`.

---

## Flash the firmware

Needs the **VL53L0X library by Pololu** (not the Adafruit one). The MPU9250 is driven directly, so no IMU library is needed.

```bash
arduino-cli lib install "VL53L0X"
cd ~/o1/optimus_ws/firmware
arduino-cli compile --fqbn arduino:avr:nano optimus_sensor_hub
# Most clones have the old bootloader; if upload times out use cpu=atmega328old
arduino-cli upload  --fqbn arduino:avr:nano:cpu=atmega328old -p /dev/ttyUSB0 optimus_sensor_hub
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=115200
```

The monitor should print lines like:

```
$I,10520,120,-80,8192,30,-12,5,210,-35,410*4C
$T,10520,350,11,8190,4,1100,11,640,11*1A
$S,10600,1.0.0,0x71,1,15,0,960,312,4100,0*33
```

In the `$S` line, `0x71` is the MPU9250 `WHO_AM_I` value (`0x70` means an MPU6500 with no magnetometer) and `15` is the ToF bitmask (all four sensors live). The LED blinks when every sensor is detected and stays lit when one is missing. The full protocol is documented at the top of the `.ino` file.

## Serial port

The bridge uses a stable `by-id` link so the Nano never swaps names with the RS485 adapter or the LiDAR:

```bash
ls -l /dev/serial/by-id/
# usb-1a86_USB2.0-Serial-if00-port0               <- CH340 Nano clone (default in sensor_hub.yaml)
# usb-1a86_USB_Single_Serial_5C65150306-if00      <- ZLAC8015D RS485 adapter
# usb-Silicon_Labs_CP2102_..._0001-if00-port0     <- RPLIDAR
```

If yours differs, set `port` in `config/sensor_hub.yaml` or pass `sensor_hub_port:=/dev/serial/by-id/...` to bringup. Two identical CH340 boards without serial numbers have identical `by-id` names; in that case use `/dev/serial/by-path/...`.

## Run and check

The hub starts with the normal bringup (`sensor_hub:=true` by default; `sensor_hub:=false` disables it). Without the Nano plugged in, the node retries every 2 s and the dashboard shows the hub as "not enabled".

```bash
ros2 launch optimus_bot bringup.launch.py
ros2 topic hz /imu/data_raw            # ~50 Hz
ros2 topic echo /tof/front --once
ros2 topic echo /amr/sensor_hub/status --once
ros2 topic echo /amr/estop_button --once
```

**Keep the robot still for about 2 s after the hub connects.** The gyro bias is averaged from those samples, and the bridge restarts the average if it detects motion.

On the dashboard:

* **Robot & Sensors → Live sensor readings** shows the ToF ring, the IMU attitude indicator, and stream rates for the hub, IMU, ToF and E-stop button.
* **The 3D model** draws the four ToF beams at their measured length. Click **ToF ring** or **IMU** for live values.
* **Map & Nav**: the map draws the four ToF cones around the robot (**ToF** layer toggle), and the status bar shows the closest ToF reading and the hardware stop button.
* **Robot & Sensors → health list** has the Sensor Hub, ToF Ring, IMU and E-stop Button entries from `amr_system_manager`.
* **Battery** labels switch from "simulated" to "measured by sensor hub".

## What the robot does with the data

| Data | Used by |
|---|---|
| `/tof/*` | Nav2 `tof_layer` in the local and global costmaps. A reading of `max_range` means no target and clears the cone. |
| `/amr/estop_button` | `amr_system_manager` enters EMERGENCY_STOP when the button is pressed, so the robot does not resume a goal on its own when power returns. Clear it from the dashboard as usual. |
| `/amr/sensor_hub/battery` | Republished by `amr_system_manager` on `/amr/battery_state` (`location: sensor_hub`). It falls back to the simulated battery if the hub goes quiet for 5 s. |
| `/imu/data_raw` | Dashboard. With `imu_fusion:=true`, also fused into odometry (below). |
| `/imu/mag` | Dashboard only. |

## IMU fusion (optional)

```bash
ros2 launch optimus_bot bringup.launch.py imu_fusion:=true   # default: false
```

`robot_localization` (`config/ekf.yaml`) combines wheel speed with the gyro
turn rate and publishes TF `odom -> base_link` in place of the drivetrain node.
`/odom` stays wheel-only; the fused result is `/odometry/filtered`.

Before turning it on for navigation:

1. Check the IMU orientation (checklist below). A wrong sign makes the heading
   turn the wrong way.
2. Turn the robot 360 degrees on the spot and compare
   `ros2 run tf2_ros tf2_echo odom base_link` with the real heading, with and
   without fusion. Keep whichever is closer.

## Calibration checklist

| Item | Where | How |
|---|---|---|
| Battery voltage | `sensor_hub.yaml` → `battery_voltage_scale` | Measure the pack with a multimeter. Set the scale to `multimeter / dashboard`. The internal 1.1 V reference is only ±10 % accurate. |
| ToF positions and height | `sensor_hub.xacro` | Measure each sensor's position on the body and its beam height above the wheel axle. |
| ToF trusted range | `sensor_hub.yaml` → `tof_max_range` | Lower it if the floor or the robot's own parts show up as obstacles. |
| IMU orientation | `sensor_hub.xacro` → `imu_roll/pitch/yaw` | When the robot is level, `/imu/data_raw` should read about +9.8 m/s² on Z. When it turns left, angular velocity Z should be positive. |
| E-stop polarity | firmware `ESTOP_PRESSED_LEVEL` | Only change it if you must use a normally-open contact (this loses the broken-wire fail-safe). |
