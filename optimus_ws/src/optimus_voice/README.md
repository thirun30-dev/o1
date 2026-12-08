# optimus_voice — "Optimus, ..." voice control for the Optimus AMR

Speak to the robot through the laptop mic. Commands go to Nav2,
and Optimus answers in a deep, robotic commander voice.

```
Laptop mic ─► Vosk (offline STT) ─┐
                                  ├─► wake word "Optimus" ─► intent parser ─► Nav2 actions
Typed text ───────────────────────┘        /optimus/voice/text_command        (navigate_to_pose,
                                                                              follow_waypoints,
Replies ◄─ /optimus/voice/response ◄─ Piper/espeak + sox FX ◄──────────────    spin, drive_on_heading)
```

## Commands (all start with "Optimus")

| Say | What happens |
|---|---|
| go to the loading bay / navigate to point one / just "packing" | NavigateToPose to that waypoint (fuzzy matched, aliases ok) |
| start auto navigation / start patrol / patrol in a loop | FollowWaypoints through the `patrol:` list (loop repeats) |
| go home / return to the dock | Navigate to `home` |
| move forward 2 meters / go back 50 centimeters | DriveOnHeading (Nav2 collision checking stays on) |
| turn left / turn right 45 degrees / turn around | Spin |
| stop / halt / cancel / emergency stop | Cancel goal and publish zero `cmd_vel` |
| save this location as charging corner | Writes current map pose into waypoints.yaml |
| where are you / battery status / what places can you go to / who are you | Spoken reports |

Say just "Optimus", and it answers "I am listening" and waits 6 s for the command.

> **Note:** Voice "stop" is a convenience and does not replace your hardware E-stop.

## Install (Ubuntu, robot computer)

```bash
sudo apt install sox espeak-ng pulseaudio-utils
pip install vosk sounddevice          # add --break-system-packages on 24.04

# Speech model (offline, ~36 MB, Indian English)
cd ~ && wget https://alphacephei.com/vosk/models/vosk-model-small-en-in-0.4.zip && unzip vosk-model-small-en-in-0.4.zip

# Optional, much better voice: Piper neural TTS + a deep male voice
pip install piper-tts
mkdir -p ~/piper && cd ~/piper
wget https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/ryan/high/en_US-ryan-high.onnx{,.json}
```

Without Piper, it falls back to espeak-ng automatically, using the same effect chain.

## Build & run

The package is part of `~/optimus_ws/src` and is built with the rest of the workspace.

```bash
cp ~/optimus_ws/src/optimus_voice/config/waypoints.yaml ~/optimus_waypoints.yaml   # editable copy
cd ~/optimus_ws && colcon build --packages-select optimus_voice && source install/setup.bash

# Bring up your robot + Nav2 (localization or SLAM) first, then:
ros2 launch optimus_voice voice.launch.py waypoints_file:=$HOME/optimus_waypoints.yaml

# Test the voice alone
ros2 run optimus_voice say "Optimus online. Awaiting orders."

# Test without a mic
ros2 topic pub --once /optimus/voice/text_command std_msgs/String "{data: 'optimus go to the loading bay'}"
```

Pick a mic with `python3 -m sounddevice` and set `mic_device`.

The voice node uses its **own** list of places (`waypoints_file`, default
`config/waypoints.yaml`), separate from the location manager's saved locations. The
shipped coordinates are placeholders - drive to each place and say
"Optimus, save this location as <name>", or edit the file, before relying on
voice navigation on the real robot.

## With the robot

```bash
ros2 launch optimus_bot bringup.launch.py use_voice:=true
```

Speech is recognised offline from the computer's microphone (Vosk). Typed
commands go to `/optimus/voice/text_command`; replies are published on
`/optimus/voice/response`.
