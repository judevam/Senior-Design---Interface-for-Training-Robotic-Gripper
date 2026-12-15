# Senior Design Robotics Teleoperation Setup Guide

This guide covers setting up the host environment, VR headset streaming pipeline, microcontroller firmware, and data recording to teleoperate the Unitree Dex3-1 robotic hand replica using a PICO 4 Ultra VR headset, an ESP32, and a RealSense wrist camera.

**System overview**

```
PICO controller -> (Wi-Fi) -> PC Service -> laptop_script.py -> MQTT -> ESP32 -> servos
                                                |                          |
                                                |  <-- servo state (MQTT) --
                                                +--> episode folder: controller data, servo state,
                                                     RealSense video/depth, latency report
```

All telemetry is timestamped on the laptop's clock, so controller data, servo data and camera frames can be aligned afterwards.

**Quick start (after everything is installed)**
1. Start Mosquitto on the host, and `runService.sh` in a container terminal.
2. Connect the headset app to the laptop's IP (Send on) and wake the right controller.
3. Power the ESP32 (running `gripper_main.py`) and wait for `MQTT OK`.
4. Plug the RealSense into a USB 3 port.
5. In a container terminal: `python ~/PATH_TO_laptop_script.py --task "description"`.
6. Press **B** on the right controller to start/stop recording, **A** to switch speed.

---

## 1. Prerequisites & Software Installation

### Host Operating System (CachyOS / Arch-based vs. Ubuntu)
- **If your host machine runs CachyOS (or another non-Ubuntu Linux distro):** run the XR Robotics service inside an Ubuntu container via **Distrobox**, as the precompiled binaries target Ubuntu. (Ubuntu 22.04 and 24.04 builds of the PC Service exist; use the `.deb` that matches your container.)
- **If your host machine already runs Ubuntu natively:** skip all `distrobox enter xr` steps below and run the commands in your normal terminal.

### XR Robotics Repositories
Install the following from the official [XR-Robotics GitHub organization](https://github.com/XR-Robotics) on your host machine/container and PICO 4 Ultra:
1. **Host PC Service & SDK:** `roboticsservice` and the Python SDK from [XRoboToolkit-PC-Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) and [XRoboToolkit-PC-Service-Pybind](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind).
   - In a minimal Ubuntu container, install `xdg-utils` first (`sudo apt install -y xdg-utils`), or the `.deb` post-install step fails with `Could not find xdg-icon-resource`. Then run `sudo dpkg --configure -a`.
2. **PICO 4 VR Application:** the XR Robotics APK from [XRoboToolkit-Unity-Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client).
3. **Microcontroller IDE:** [Thonny](https://thonny.org/) on the host, to flash and run MicroPython on the Cytron Robo ESP32.

### Python environment (inside the container)
The SDK is built into a Python 3.10 virtual environment (`~/xr310`). Ubuntu 24.04 ships Python 3.12, whose `setup.py` build of the SDK fails, so we create a 3.10 environment with `uv`.

Install the extra packages the scripts need:

```bash
source ~/xr310/bin/activate.fish          # bash users: source ~/xr310/bin/activate
python -m pip install paho-mqtt numpy opencv-python-headless pyrealsense2
```

### MQTT broker (host)
The laptop and ESP32 communicate through a Mosquitto broker running on the **host** (not the container; the container shares the host network, so `localhost` works).

```bash
sudo pacman -S mosquitto                  # Ubuntu host: sudo apt install mosquitto mosquitto-clients
```

Make the broker listen on all interfaces so the ESP32 can reach it. Put these two lines in `/etc/mosquitto/mosquitto.conf`:

```
listener 1883 0.0.0.0
allow_anonymous true
```

```bash
sudo systemctl enable --now mosquitto
ss -tlnp | grep 1883                      # should show 0.0.0.0:1883
```

Open the firewall if one is active (for example `sudo ufw allow 1883/tcp`, plus the PC Service port shown by `ss -tlnp | grep RoboticsService`). A system upgrade can reset the Mosquitto config, so recheck it if the ESP32 suddenly cannot connect.

> `allow_anonymous true` is fine on a private router or phone hotspot, but anyone on a shared network could publish to your broker. Use a private network whenever the servos are powered.

### RealSense wrist camera (D405)
1. **Host:** add a udev rule so your user can open the camera (the official file is `99-realsense-libusb.rules` in the [librealsense repo](https://github.com/IntelRealSense/librealsense/tree/master/config)), or the minimal rule:
   ```bash
   echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="8086", MODE="0666"' | sudo tee /etc/udev/rules.d/99-realsense.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
   (Installing the AUR `librealsense` package is not required, and its build can fail on a firmware download.)
2. **Container:** `sudo apt install -y libusb-1.0-0` (the `pyrealsense2` wheel bundles the rest).
3. Plug the camera into a **USB 3** port, then confirm with `lsusb -t` (it should show `5000M`). If you need more reach, use an **active** USB 3 extension cable; long passive cables are unreliable.

### ESP32 MicroPython libraries
In Thonny, set the interpreter to *MicroPython (ESP32)* and install the MQTT library on the board: *Tools -> Manage packages -> `micropython-umqtt.simple`*. A freshly flashed board does not have it.

---

## 2. Host Machine Terminal Setup

You need **two container terminals** running concurrently (plus Thonny for the ESP32).

### Terminal 1: Start the XR Robotics Service
```bash
distrobox enter xr
cd /opt/apps/roboticsservice
bash runService.sh
```
Leave it running.

### Terminal 2: Run the laptop script
`laptop_script.py` receives the PICO inputs, forwards them over MQTT to the ESP32, and records data when you start an episode.

```bash
distrobox enter xr
source ~/xr310/bin/activate.fish
python ~/PATH_TO_laptop_script.py --task "pick up the cube"
```
*(Replace `~/PATH_TO_laptop_script.py` with the real path. `activate.fish` is for the Fish shell; bash users use `activate`. `--task` is optional and is saved in each episode's metadata.)*

You should see: `Ready. Press B (right controller) to start/stop an episode, A to toggle slow/fast.`

> **Never run `laptop_script.py` from Thonny's Run button.** Thonny sends the open tab to the ESP32's MicroPython, which fails with `SyntaxError: *x must be assignment target` (and cannot run `termios`, `numpy`, etc.). Run it only from the container terminal.

### Optional diagnostics terminal
```bash
distrobox enter xr
source ~/xr310/bin/activate.fish
which python                              # should print ~/xr310/bin/python
```

---

## 3. PICO 4 Ultra Headset Configuration

1. Connect the **PICO 4** to the **same Wi-Fi network** as your host laptop.
2. Find your laptop's IPv4 address (`ip a`, look at `wlan0`). It can change after reconnecting.
3. Launch the **XR Robotics Toolkit** app on the PICO 4.
4. **Top Right (`PC Service` field):** enter your laptop's IP address.
5. **Bottom Left (Tracking & Streaming toggles):** select:
   - **Head** tracking
   - **Controller** tracking
   - **Hand** tracking
   - **Send Data**
   - **Control**
6. **Bottom Right (Status indicator):** confirm **PC Connection Established**.

> **Headset going to sleep:** the headset sleeps when taken off, which drops the connection. Covering the small proximity sensor between the lenses with tape, plugging in USB-C power, and setting the longest sleep timeout are the options we tried or found; verify on your unit. The headset must stay pointed at the controller, since its cameras track it.

---

## 4. Servo Zero-Position Calibration

Before teleoperating, tension the tendon cables and record each servo's resting zero position:

1. Connect the **Cytron Robo ESP32** to your laptop via USB and open **Thonny**.
2. Run `spool_adjust.py` to adjust the spools until there is no slack in the string, with the fingers at their natural resting position.
3. Run `set_zero.py` to save the current servo positions as the zero position. This writes a `zero.json` file on the ESP32.

**Travel limit:** each servo moves from its zero position up to `LIMIT_DEG` (250 degrees by default in `gripper_main.py`). Position mode cannot cross the encoder's 0/4095 seam, so `zero + travel` must stay at or below 4095:

```
maximum zero (steps) = 4095 - LIMIT_DEG * 4096 / 360
```

| `LIMIT_DEG` | Each zero must be at or below |
| :--- | :--- |
| 250 (default) | 1251 |
| 300 | 682 |

`gripper_main.py` prints an error and stops if this is violated. If you change `LIMIT_DEG`, change it in `set_zero.py` too, so its warning stays correct. Re-run `set_zero.py` whenever a hub or cable is remounted or re-tensioned; the saved zeros describe the encoder position, so they stay valid on a replacement ESP32 as long as the servos are untouched.

---

## 5. ESP32 Firmware Setup & Execution

The ESP32 program is `gripper_main.py`. These files must be on the board: `gripper_main.py`, `sts.py` (the STS3215 bus-servo driver) and `zero.json`.

1. In **Thonny**, set the interpreter to *MicroPython (ESP32)* (shown in the bottom-right corner).
2. Edit the configuration at the top of `gripper_main.py`:
   - `SSID`: your Wi-Fi network name (2.4 GHz, same network as the laptop and PICO)
   - `PASSWORD`: your Wi-Fi password (**do not commit real credentials to GitHub**)
   - `BROKER_IP`: your host laptop's IP address
3. Open `gripper_main.py` and press **Run** (F5). The shell should print `Servo 1/2/3 OK`, `Wi-Fi OK`, and `MQTT OK`.

### Development vs. untethered use
- **While developing:** keep `main.py` on the board **empty**. A non-empty `main.py` runs on every boot (and Thonny reboots the board before each Run), which blocks your other scripts. To get the prompt back from a running program, press Stop or Ctrl+C.
- **Untethered:** put a single line in `main.py`:
  ```python
  import gripper_main
  ```
  The program then starts on power-up. The ESP32 already talks to the laptop over Wi-Fi, so recording works the same untethered. Differences: it needs its own power, the `REC:` lines in Thonny are not visible (use the laptop terminal), and `BROKER_IP` is fixed in the file, so the laptop needs a stable IP (a phone hotspot or router with a reserved address).
- Start Mosquitto and the laptop script before powering the ESP32. If the broker is down, the ESP32 resets in a loop until it is up.

**Failsafe:** if the laptop script stops or the link stalls (about 0.8 s without fresh messages), the servos return to their zero positions.

---

## 6. How to Use & Controller Mapping

Triggers and the joystick map **analog inputs directly to absolute servo positions**: how far you press sets how far the finger retracts. The thumb swivel uses fixed preset positions. A and B are on the **right** controller.

| PICO 4 Controller Input | Gripper Action | Behavior |
| :--- | :--- | :--- |
| **Joystick (push up)** | **Servo 1 (thumb flexion)** | Position follows how far you push; release to return to rest. Pulling down does nothing. |
| **Joystick (left / right flick)** | **Thumb swivel (micro servo, D19)** | Each flick steps through three presets: 60, 87 (center, start), 110. Flicking right moves toward 60, left toward 110. Flicking past an end does nothing. The stick must return to center before the next flick counts. |
| **Index trigger** | **Servo 2 (index finger flexion)** | Squeeze proportionally to retract; release to extend. |
| **Grip (middle finger)** | **Servo 3 (third finger flexion)** | Squeeze proportionally to retract; release to extend. |
| **Button A** | **Toggle speed profile** | Each new press switches between **slow** (default at startup) and **fast**. |
| **Button B** | **Start / stop recording** | See section 7. |

Speed profiles:

| Profile | Track speed | Return speed | ACC |
| :--- | :--- | :--- | :--- |
| slow (default) | 1600 | 1400 | 150 |
| fast | 4000 | 2000 | 254 |

The active profile stays until you press A again, and the Thonny shell prints `SPEED PROFILE: ...` on every switch.

Tunable settings (top of `gripper_main.py`): `LIMIT_DEG`, `PROFILES`, `THUMB_POSITIONS`, `THUMB_FLIP` (swap flick direction), `SIGN` (flip a servo's direction), `SMOOTH_TAU_MS`, `STATE_MS`. If pushing the stick up does the wrong thing on your controller, flip the sign of `inputs["y"]` in `amounts()`.

> Test with the spools unloaded first. Servos run from the 12 V supply; the thumb micro servo needs its own 5 V supply with a common ground to the ESP32.

---

## 7. Recording Data

Recording is controlled entirely by `laptop_script.py` on the laptop; the ESP32 only prints the status it receives.

1. **Press B** on the right controller. The laptop prints `B pressed: starting camera...`, then after 1-2 seconds `Recording to ...`.
2. **Wait for `Recording to ...` before moving.** Anything earlier is not saved.
3. Teleoperate as normal.
4. **Press B again** to stop. The laptop prints `Episode saved: ...`, the latency summary, and the alignment result.

Presses within 1.5 s of the last toggle are ignored. With the ESP32 connected by USB, the Thonny shell also shows `REC: STARTING...`, `REC: RECORDING -> ep_<ts>`, `REC: STOPPED ...` and a `LATENCY:` line. Stop the script with **Ctrl+C** and let it finish (up to 15 s) so the RealSense file closes properly.

Requirements while recording: the ESP32 is running and connected to the broker (otherwise `state_<ts>.csv` is empty and the latency/aligned files cannot be produced), and the RealSense is plugged into the laptop.

### Output layout
Each episode is saved in `~/episodes/ep_YYYY-MM-DD_HH-MM-SS/`, and every file inside carries the same timestamp:

| File | Contents |
| :--- | :--- |
| `control_<ts>.csv` | ~60 Hz: trigger, grip, joystick axes, A/B buttons, controller 6DoF pose, headset pose, SDK timestamp, laptop timestamp |
| `state_<ts>.csv` | ~20 Hz from the ESP32: actual servo positions, commanded goals, thumb angle, speed profile (`slow`/`fast`) |
| `camera_<ts>.csv` | per-frame RealSense timestamps (camera clock and laptop arrival time) and the depth filename |
| `aligned_<ts>.csv` | one row per camera frame: controller, inputs, servo positions and goals interpolated to the frame time, plus `video_frame` (index into the mp4) and the depth filename |
| `camera_<ts>.mp4` | color video |
| `depth_<ts>/` | 16-bit depth PNGs aligned to color; meters = pixel value x `depth_scale` (stored in the meta file) |
| `realsense_<ts>.db3` | raw color + depth recording (RealSense ROS2/rosbag2 format; open with `realsense-viewer` or `pyrealsense2`) |
| `latency_<ts>.csv` | controller-to-servo latency for this episode (section 8) |
| `meta_<ts>.json` | task text, clock definitions, depth scale, resolution, column notes, start time |

`~/episodes/latency_summary.csv` appends the latency rows of every episode, with episode name, date and time columns (turn off with `WRITE_SUMMARY = False`).

Settings at the top of `laptop_script.py`: `TOGGLE` (which button records), `SAVE_BAG`, `SAVE_MP4`, `SAVE_DEPTH_PNG`, `RUN_LATENCY`, `RUN_ALIGN`, `TS_FORMAT`.

### Timestamps and alignment
- Controller, command and servo-state timestamps use the laptop's `time.time_ns()` (Unix epoch).
- RealSense frames use the camera's **global time**, which the driver maps onto the host clock (measured offset to the laptop clock: roughly 8-9 ms, mostly frame transfer delay).
- Keep the laptop clock accurate. If the camera ever runs on a different computer, sync both clocks with NTP/chrony.

### Camera and disk notes
- Default stream is 640x480 at 30 fps. The raw `.db3` recording is large (on the order of GB per minute); check free space with `df -h`.
- Check `camera_<ts>.csv`: frame numbers should rise by 1 per row; gaps mean dropped frames in the PNG/mp4 outputs (the alignment step prints a warning).

---

## 8. Latency Measurement

When an episode stops, the laptop script automatically measures, for each press of joystick-up, trigger, grip and each thumb flick:
- **Controller input -> commanded servo goal** (communication and processing delay)
- **Controller input -> servo actually moving** (adds servo acceleration)

Results go to `latency_<ts>.csv` in the episode folder (median, min, max and sample count per input, plus a combined row for the three spool inputs).

**Limits to be aware of:**
- Resolution is about +/-50 ms, because servo state is logged at 20 Hz. The thumb value is the commanded angle (that servo has no feedback), so it excludes mechanics.
- The delay between the operator's hand moving and the laptop first seeing the value (headset tracking and the headset-to-PC Wi-Fi hop) is **not** measured. The SDK's own timestamp is on a different clock, so only its jitter is meaningful.
- Press each input several times per episode, or the report says `no presses detected`.

---

## 9. Notes for Data Users

- **Pose frame:** `ctrl_*` and `head_*` columns are the PICO tracking poses, `[x, y, z, qx, qy, qz, qw]`, in the headset's tracking frame. No offset to a fingertip or wrist frame has been applied. The quaternion order is assumed, not verified.
- **Servo data:** `pos*` and `goal*` are raw servo steps (4096 per turn). Degrees from the zero position are `(pos - zero) / (4096 / 360) * sign`, using the zeros in `zero.json` and the `SIGN` setting. These are **spool angles**, not Dex3 joint angles: each tendon curls all joints of a finger at once. Keep a copy of `zero.json`, `LIMIT_DEG` and `SIGN` with the dataset; the current firmware does not publish them, so the `robot` field in the meta file stays empty.
- **Timing:** servo state is stamped when it reaches the laptop, so it trails the real position by the Wi-Fi/MQTT delay (tens of ms). The aligned file uses the camera's capture timestamps.
- **Button columns:** the `A` column records speed-profile toggles and the `B` column records the start/stop presses.
- **Depth:** 16-bit PNGs (meters = pixel x `depth_scale`), aligned to color. The `.db3` holds the raw streams.
- **Not recorded:** controller IMU, and the thumb swivel's actual position (only the commanded angle is logged).

---

## 10. Known Limitations

- **No raw controller IMU.** The SDK exposes 6DoF pose for the controllers; acceleration data exists only for body joints and motion trackers. Velocity can be derived from pose afterwards.
- **No controller haptics.** The SDK has no function for sending vibration to the headset. Feedback would need a vibration motor on the device itself, driven by the ESP32.
- **Open-loop thumb swivel:** the micro servo reports no position, so its logged angle is the commanded one.
- **Headset sleep** disrupts the connection (see section 3).
- **The RealSense is USB-only** and must stay connected to the laptop.

---

## 11. Troubleshooting

| Symptom | Likely cause / fix |
| :--- | :--- |
| `ConnectionRefusedError` in `laptop_script.py` | Mosquitto is not running: `sudo systemctl enable --now mosquitto`. |
| `OSError: [Errno 104] ECONNRESET` on the ESP32 | Broker only listens on localhost. Check `ss -tlnp \| grep 1883` shows `0.0.0.0:1883`, the firewall allows 1883, and `BROKER_IP` matches the laptop's current IP. |
| `Wi-Fi Internal State Error` on the ESP32 | Press EN to hard-reset; make sure the network is 2.4 GHz. |
| `SyntaxError: *x must be assignment target` in Thonny | You ran `laptop_script.py` (or a copy of it) on the ESP32. Run the laptop script only in the container terminal; run `gripper_main.py` from Thonny. |
| ESP32 keeps running a program and Thonny cannot run other scripts | A non-empty `main.py` runs on every boot. Empty `main.py` during development (section 5). |
| `ImportError: no module named 'umqtt'` on the ESP32 | Install `micropython-umqtt.simple` from *Tools -> Manage packages*. |
| `NO zero.json` or "travel crosses the 0/4095 wrap" | Run `set_zero.py`, or lower `LIMIT_DEG` / re-run `set_zero.py` at a lower zero (section 4). |
| `Servo N NOT FOUND` | Check the servo bus 12 V supply, TX/RX wiring (pins 17 and 16), and servo IDs. |
| Pressing B does nothing | Confirm the laptop script's `Ready.` line mentions B, wake the right controller (Home button), and check the SDK reports B with a short loop printing `xrt.get_B_button()`. |
| PICO cannot connect to the PC Service | Same network? Correct IP? Firewall open for the PC Service port? Campus networks may block device-to-device traffic; use a phone hotspot or router. |
| `device missing` in the service output | Headset went to sleep or Wi-Fi dropped; wake it and reconnect the app. |
| All input values are zero | Controller asleep or untracked; press its Home button and keep it in view of the headset. |
| `libusb-1.0.so.0` error from `pyrealsense2` | `sudo apt install -y libusb-1.0-0` in the container. |
| RealSense recording fails to start | The current `pyrealsense2` records `.db3` files; make sure the filename ends in `.db3`. Check the camera is on USB 3 and the udev rule is installed. |
| `distrobox enter` fails with `ptsname: Inappropriate ioctl for device` | Reboot after a system upgrade, then retry in a normal terminal window. |
| Servos stutter / return to zero repeatedly | Watch the Thonny shell for `INACTIVE`, `lag`, or `stale dropped` lines (network lag). Use a dedicated router or hotspot. |
| Servos stuck in wheel mode after an old test script | Run a position-mode script, or write register 33 = 0 on each servo. |
