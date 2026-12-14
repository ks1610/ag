# Gesture servo controller (standalone ROS 2 Jazzy)

## Layout

Copy `scripts/` and `launch/` into `~/ag-interact/ag/`:

```text
ag-interact/ag/
├── hand_gesture_recognition/
│   ├── config.py          
│   ├── main.py            
│   ├── gesture_classifier.py
│   ├── hand_detector.py
│   └── motion_analyzer.py
├── scripts/
│   ├── gesture_servo_controller.py   
│   └── servo_config.py                
├── launch/
│   └── gesture_control.launch.py      
└── serial_bridge.py                   
```

No files in `~/ag` are modified. `~/ag` is sourced only to reuse its ROS 2 environment.

## Input message

Publish `std_msgs/msg/String` to `/gesture/recognized` using JSON:

```json
{"gesture":"WAVE","handedness":"Right"}
{"gesture":"THUMBS_UP","handedness":"Left"}
```

For `THUMBS_UP`, handedness must be `Left` or `Right`. `WAVE` ignores handedness.

## Launch

Terminal 1: run the existing serial bridge exactly once. Use whichever existing command is configured for the hardware. If the active bridge is the standalone file in this repository:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ag/install/setup.bash
cd ~/ag-interact/ag
python3 serial_bridge.py
```

Terminal 2: launch the controller:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ag/install/setup.bash
cd ~/ag-interact/ag
ros2 launch "$PWD/launch/gesture_control.launch.py"
```

Terminal 3: test without the camera first:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ag/install/setup.bash
ros2 topic pub --once /gesture/recognized std_msgs/msg/String \
  '{data: "{\"gesture\":\"WAVE\",\"handedness\":\"Right\"}"}'
```

Then test right/left thumbs-up:

```bash
ros2 topic pub --once /gesture/recognized std_msgs/msg/String \
  '{data: "{\"gesture\":\"THUMBS_UP\",\"handedness\":\"Right\"}"}'
```

```bash
ros2 topic pub --once /gesture/recognized std_msgs/msg/String \
  '{data: "{\"gesture\":\"THUMBS_UP\",\"handedness\":\"Left\"}"}'
```

## Important integration with the current webcam program

The existing `hand_gesture_recognition/main.py` currently displays the gesture and handedness but does not publish them to ROS 2. It must publish the JSON message above when a gesture is confirmed. Create a ROS 2 publisher on `/gesture/recognized` (`std_msgs/msg/String`) and publish:

```python
msg = String()
msg.data = json.dumps({"gesture": gesture_label, "handedness": handedness})
gesture_publisher.publish(msg)
```

Only publish confirmed `WAVE` or `THUMBS_UP` events, preferably on the transition into a gesture rather than on every camera frame. Keep the existing detector/classifier/motion-analyzer logic unchanged.

## Safety and assumptions

- `INITIAL_POSITIONS` assumes the physical mechanism is already at Start: S0=0, S1=180, S2=0, S3=0 when the controller starts. Verify this manually before enabling servo power.
- The interlock allows servo 0 or 3 only when estimated S1 < 90 degrees AND estimated S2 > 90 degrees.
- Before any gesture sequence, the controller moves S1 to 0 and S2 to 180 to clear the interlock.
- WAVE performs three cycles of S3: 70 -> 100 -> 70, then returns S2 to Home (0).
- The right THUMBS_UP action moves S1 to 0, then S0 to 180. The left action moves S2 to 180, then S3 to 0.
- The node estimates position from command timing. The current `G`/`servo` protocol has no physical angle feedback; this is not a safety-rated hardware interlock. Calibrate movement times and test with servo power/motor loads safely isolated.
- Because the user's interlock wording requires both S1 and S2 to be clear, the controller includes safe-preposition commands (S1=0, S2=180) before WAVE and THUMBS_UP. S1 remains at 0 after each action; S2 returns to 0 only at the end of WAVE.
