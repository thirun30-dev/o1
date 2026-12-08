# MPU9250 on the Raspberry Pi 5

The IMU is wired to the Pi's I2C pins. The Pi (Ubuntu Server 24.04, ROS 2
Jazzy) publishes it, and the laptop (Ubuntu 24.04, ROS 2 Jazzy) receives it
over the network. The Arduino Nano is not needed for the IMU.

## Wiring (Pi powered off)

| MPU9250 | Pi 5 header |
|---|---|
| VCC | pin 1 (3.3 V, **never 5 V** on this wiring) |
| GND | pin 6 |
| SCL | pin 5 (GPIO3) |
| SDA | pin 3 (GPIO2) |

Leave AD0, INT, NCS, FSYNC, EDA and ECL unconnected (address 0x68). Keep the
wires under 30 cm.

## 1. Prepare the Pi (once, needs internet)

```bash
sudo apt update
sudo apt install -y i2c-tools python3-smbus2 python3-colcon-common-extensions
sudo usermod -aG i2c $USER
echo i2c-dev | sudo tee /etc/modules-load.d/i2c-dev.conf
grep i2c_arm /boot/firmware/config.txt    # expect dtparam=i2c_arm=on (add it if missing)
echo 'export ROS_DOMAIN_ID=42' >> ~/.bashrc    # same as the laptop
sudo reboot
```

## 2. Copy the code (from the laptop)

```bash
rsync -av --relative ~/o1/optimus_ws/./src/optimus_bot <user>@<pi-ip>:~/optimus_ws/
```

## 3. Check the hardware (on the Pi, board flat and still)

```bash
i2cdetect -y 1                 # must show 68 (0c appears only after step below)
python3 ~/optimus_ws/src/optimus_bot/scripts/mpu9250.py
```

Every line should say `PASS`. A `WARN` about the magnetometer means the board
has an MPU6500 chip; the gyro, which odometry uses, still works.

## 4. Build and run (on the Pi)

```bash
cd ~/optimus_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select optimus_bot --symlink-install \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch optimus_bot pi_imu.launch.py
```

## 5. Check from the laptop (same network)

```bash
ros2 topic hz /imu/data_raw                 # about 50 Hz
ros2 topic echo /amr/pi_imu/status --once
```

If the topics do not appear: both machines need `ROS_DOMAIN_ID=42`, and some
college/office Wi-Fi blocks the multicast ROS 2 uses for discovery (try a phone
hotspot or your own router). `timedatectl` on both must report
`System clock synchronized: yes`, otherwise odometry fusion drops the data.

Then start the robot on the laptop with the Nano bridge off:

```bash
ros2 launch optimus_bot bringup.launch.py sensor_hub:=false
```

If bringup runs on the Pi itself, it starts the IMU node for you
(`pi_imu:=auto`); do not run `pi_imu.launch.py` as well.

## 6. Orientation and fusion

Fusion is **on by default**. Mount the board flat and rigid with its X arrow
toward the robot front. Turning the robot left must give a positive
`angular_velocity.z`. If the board is mounted differently, set
`imu_roll/pitch/yaw` in `description/sensors/sensor_hub.xacro`. Until that
check passes, run with `imu_fusion:=false`.

See "IMU fusion" in [SENSOR_HUB.md](SENSOR_HUB.md) for the 360 degree test.
