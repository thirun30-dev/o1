# Optimus operator app

Web dashboard and Android app for the Optimus AMR (Raspberry Pi 5, ROS 2 Jazzy).
The Pi and the phone or PC must be on the same Wi-Fi.

| Screen | What it does |
|---|---|
| Home | 3D robot with an exploded view of its parts |
| Connect | Finds the AMR, checks both are on the same network, connects, then **Ready** |
| Operate | Mapping and save, AMCL 2D pose estimate, waypoints, Nav2 goals and arrival error, joystick with three speeds, odometry, power, encoders, IMU |
| Robot | Robot and sensor details with live values and a 3D twin |
| Testing | Motor tests and sensor tests with pass/fail |
| Usage | Distance, drive time, goal history, activity log, hardware used |
| **?** button | AI assistant, including manufacturer contact details |

A value that is missing or stale shows as `—`.

## Fill in first

`server/manufacturer.json` is empty. Add the company, email, phone and address;
the assistant quotes them exactly as written.

## Install on the Pi

Needs a built `optimus_ws` and rosbridge:

```bash
sudo apt install ros-jazzy-rosbridge-server python3-tornado python3-venv
```

Build the web app on a PC (Node 22 or newer) and copy the project to the Pi:

```bash
npm install
npm run build
rsync -a --exclude node_modules --exclude android --exclude .venv --exclude .env.server \
  ./ optimus@<pi-ip>:o1/web_dashboard/
```

AI assistant (optional, needs internet on the Pi). Without it the assistant
gives offline answers from `server/knowledge.md`.

```bash
cd ~/o1/web_dashboard
python3 -m venv --system-site-packages .venv
.venv/bin/pip install anthropic
echo 'ANTHROPIC_API_KEY=your-key' > .env.server
chmod 600 .env.server
```

The assistant uses `claude-opus-5-5` (change with `OPTIMUS_CHAT_MODEL`).
Server-side refusal fallbacks are on, so a declined request may be answered by
another Claude model. API use is billed to the key's account.

## Run

```bash
# terminal 1: the robot
ros2 launch optimus_bot bringup.launch.py
# terminal 2: the app
ROS_DOMAIN_ID=42 ~/o1/web_dashboard/scripts/start_app.sh
```

The app connects by itself once your device and the AMR are on the same network
(the access code is asked once and remembered). Devices outside the robot's local
network cannot control it.

Use the same `ROS_DOMAIN_ID` in both. The second terminal prints the address and
the 8-character access code (also in `~/optimus_data/app_token`). Open the
address in a browser on the same Wi-Fi.

To start on boot, edit the user and paths in `scripts/optimus-app.service`, then:

```bash
sudo cp scripts/optimus-app.service /etc/systemd/system/
sudo systemctl enable --now optimus-app
```

## Android app

The Android project is in `android/`. It needs JDK 21 and the Android SDK in
`~/Android/Sdk` (`platform-tools`, `platforms/android-37.0`,
`build-tools/36.0.0`). Then:

```bash
scripts/build_apk.sh        # writes optimus.apk (debug build, Android 8+)
```

Install it by copying `optimus.apk` to the phone and opening it, or with
`adb install -r optimus.apk`. In the app, type the Pi address, for example
`192.168.1.20:8080`. On Android 17 or newer, allow the Nearby devices permission
when asked, or the app cannot reach the Pi.

Without the APK, the web page also works on a phone through "Add to Home screen".

## 3D model

`public/models/robot.glb` is the AMR, measured from the SolidWorks views in
`O1_design/Images`. The electronics inside the body are placed for illustration.
It is made with Blender (`tools/blender/robot.blend`). To rebuild it after
changing the script:

```bash
blender --background --factory-startup --python tools/blender/make_robot.py
npm run build
```

## Safety and limits

- The on-screen E-STOP sends zero velocity through ROS. It does not replace the
  hardware emergency stop.
- Traffic on the Wi-Fi is plain HTTP, and ROS 2 itself is not authenticated.
  Use a private, password-protected network.
- Power readings cover the Pi 5 rails (`vcgencmd`) and the battery only if a
  monitor is fitted. Other components have no voltage sensor.
- Arrival error is measured against the AMCL pose, not the real floor position.
- A browser cannot read the Wi-Fi name, so the check tests that the Pi answers
  and how fast.

## Test without the robot

`tools/mock_robot.py` publishes invented data. Use an isolated ROS domain:

```bash
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash && source ~/o1/optimus_ws/install/setup.bash
python3 tools/mock_robot.py &
scripts/start_app.sh
```
