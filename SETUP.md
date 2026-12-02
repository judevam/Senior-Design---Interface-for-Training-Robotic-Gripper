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

---

## 1. Prerequisites & Software Installation

### Host Operating System (CachyOS / Arch-based vs. Ubuntu)
- **If your host machine runs CachyOS (or another non-Ubuntu Linux distro):** run the XR Robotics service inside an Ubuntu container via **Distrobox**, as the precompiled binaries target Ubuntu. (Ubuntu 22.04 and 24.04 builds of the PC Service exist; use the `.deb` that matches your container.)
- **If your host machine already runs Ubuntu natively:** skip all `distrobox enter xr` steps below and run the commands in your normal terminal.

### XR Robotics Repositories
Install the following from the official [XR-Robotics GitHub organization](https://github.com/XR-Robotics) on your host machine/container and PICO 4 Ultra:
1. **Host PC Service & SDK:** `roboticsservice` and the Python SDK from [XRoboToolkit-PC-Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) and [XRoboToolkit-PC-Service-Pybind](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind).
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

Open the firewall if one is active (for example `sudo ufw allow 1883/tcp`, plus the PC Service port shown by `ss -tlnp | grep RoboticsService`).

> `allow_anonymous true` is fine on a private router or phone hotspot, but anyone on a shared network could publish to your broker. Use a private network whenever the servos are powered.

### RealSense wrist camera (D405)
1. **Host:** add a udev rule so your user can open the camera (the official file is `99-realsense-libusb.rules` in the [librealsense repo](https://github.com/IntelRealSense/librealsense/tree/master/config)), or the minimal rule:
   ```bash
   echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="8086", MODE="0666"' | sudo tee /etc/udev/rules.d/99-realsense.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
2. **Container:** `sudo apt install -y libusb-1.0-0` (the `pyrealsense2` wheel bundles the rest).
3. Plug the camera into a **USB 3** port, then confirm with `lsusb -t` (it should show `5000M`).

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
python ~/PATH_TO_laptop_script.py
```
*(Replace `~/PATH_TO_laptop_script.py` with the real path. `activate.fish` is for the Fish shell; bash users use `activate`.)*

You should see `Ready. Click the right joystick to start/stop an episode.`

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

**Travel limit:** each servo moves from its zero position up to `LIMIT_DEG` (250° by default). Position mode cannot cross the encoder's 0/4095 seam, so `zero + travel` must stay at or below 4095. For 250° (about 2844 steps) that means each zero must be **1251 or lower**. `main.py` prints an error and stops if this is violated. If you change `LIMIT_DEG`, change it in `set_zero.py` too, so its warning stays correct.

---

## 5. ESP32 Firmware Setup & Execution

1. In **Thonny**, set the interpreter to *MicroPython (ESP32)*.
2. Make sure these files are on the ESP32: `main.py`, `sts.py` (the STS3215 bus-servo driver), and `zero.json`.
3. Edit the configuration at the top of `main.py`:
   - `SSID`: your Wi-Fi network name (2.4 GHz, same network as the laptop and PICO)
   - `PASSWORD`: your Wi-Fi password (**do not commit real credentials to GitHub**)
   - `BROKER_IP`: your host laptop's IP address
4. Run `main.py` (F5). The shell should print `Servo 1/2/3 OK`, `Wi-Fi OK`, and `MQTT OK`.
5. To run untethered, save `main.py` (and `sts.py`, `zero.json`) to the board (*File -> Save as -> MicroPython device*) so it runs on boot.

**Failsafe:** if the laptop script stops or the link stalls (about 0.8 s without fresh messages), the servos return to their zero positions.

---

## 6. How to Use & Controller Mapping

Triggers and the joystick map **analog inputs directly to absolute servo positions**: how far you press sets how far the finger retracts. The thumb swivel uses fixed preset positions.

| PICO 4 Controller Input | Gripper Action | Behavior |
| :--- | :--- | :--- |
| **Joystick (pull down)** | **Servo 1 (thumb flexion)** | Position follows how far you pull; release to return to rest. Pushing up does nothing. |
| **Joystick (left / right flick)** | **Thumb swivel (micro servo, D19)** | Each flick steps through three presets: 60, 90 (center), 120. Flicking right moves toward 60, left toward 120. Flicking past an end does nothing. The stick must return to center before the next flick counts. |
| **Index trigger** | **Servo 2 (index finger flexion)** | Squeeze proportionally to retract; release to extend. |
| **Grip (middle finger)** | **Servo 3 (third finger flexion)** | Squeeze proportionally to retract; release to extend. |
| **Button A** | **Slow speed profile** (default) | Track 1600, return 1400, ACC 150. |
| **Button B** | **Fast speed profile** | Track 4000, return 2000, ACC 254. |
| **Joystick click (press down)** | **Start / stop recording** | See section 7. |

The selected speed profile stays active until you press the other button. If both are pressed, B wins.

Tunable settings (top of `main.py`): `LIMIT_DEG`, `PROFILES`, `THUMB_POSITIONS`, `THUMB_FLIP` (swap flick direction), `SIGN` (flip a servo's direction), `SMOOTH_TAU_MS`, `STATE_MS`.

> Test with the spools unloaded first. Servos run from the 12 V supply; the thumb micro servo needs its own 5 V supply with a common ground to the ESP32.

---

## 7. Recording Data

Recording is built into `laptop_script.py`. Start the scripts as above, then:

1. **Click the right joystick** (press it straight down). The laptop prints `Starting camera...`, then after 1-2 seconds `Recording to ...`. The Thonny shell shows `REC: STARTING...` then `REC: RECORDING -> ep_<date>_<time>`.
2. **Wait for the "RECORDING" message before moving.** Anything earlier is not saved.
3. Teleoperate as normal.
4. **Click the joystick again** to stop. The laptop prints `Episode saved: ...` and the latency summary; Thonny shows `REC: STOPPED` and a `LATENCY:` line.

Stop the script with **Ctrl+C** and let it finish (up to 15 s) so the RealSense file closes properly.

### Output layout
Each episode is saved in `~/episodes/ep_YYYY-MM-DD_HH-MM-SS/`, and every file inside carries the same timestamp:

| File | Contents |
| :--- | :--- |
| `control_<ts>.csv` | ~60 Hz: trigger, grip, joystick axes, A/B buttons, controller 6DoF pose, headset pose, SDK timestamp, laptop timestamp |
| `state_<ts>.csv` | ~20 Hz from the ESP32: actual servo positions, commanded goals, thumb angle, speed profile |
| `camera_<ts>.csv` | per-frame RealSense timestamps (camera clock and laptop arrival time) and the depth filename |
| `camera_<ts>.mp4` | color video |
| `depth_<ts>/` | 16-bit depth PNGs aligned to color; meters = pixel value x `depth_scale` (stored in the meta file) |
| `realsense_<ts>.db3` | raw color + depth recording (RealSense ROS2/rosbag2 format; open with `realsense-viewer` or `pyrealsense2`) |
| `latency_<ts>.csv` | controller-to-servo latency for this episode (section 8) |
| `meta_<ts>.json` | clock definitions, depth scale, resolution, start time |

`~/episodes/latency_summary.csv` appends the latency rows of every episode, with episode name, date and time columns (turn off with `WRITE_SUMMARY = False`).

### Timestamps and alignment
- Controller, command and servo-state timestamps use the laptop's `time.time_ns()` (Unix epoch).
- RealSense frames use the camera's **global time**, which the driver maps onto the host clock (measured offset to the laptop clock: roughly 8-9 ms, mostly frame transfer delay).
- Keep the laptop clock accurate. If the camera ever runs on a different computer, sync both clocks with NTP/chrony.

### Camera and disk notes
- Default stream is 640x480 at 30 fps. The raw `.db3` recording is large (on the order of GB per minute); check free space with `df -h`.
- Set `SAVE_BAG`, `SAVE_MP4` or `SAVE_DEPTH_PNG` to `False` at the top of `laptop_script.py` to save space.
- Check `camera_<ts>.csv`: frame numbers should rise by 1 per row; gaps mean dropped frames in the PNG/mp4 outputs.

---

## 8. Latency Measurement

When an episode stops, the laptop script automatically measures, for each press of joystick-down, trigger, grip and each thumb flick:
- **Controller input -> commanded servo goal** (communication and processing delay)
- **Controller input -> servo actually moving** (adds servo acceleration)

Results go to `latency_<ts>.csv` in the episode folder (median, min, max and sample count per input, plus a combined row for the three spool inputs).

**Limits to be aware of:**
- Resolution is about +/-50 ms, because servo state is logged at 20 Hz. The thumb value is the commanded angle (that servo has no feedback), so it excludes mechanics.
- The delay between the operator's hand moving and the laptop first seeing the value (headset tracking and the headset-to-PC Wi-Fi hop) is **not** measured. The SDK's own timestamp is on a different clock, so only its jitter is meaningful.
- Press each input several times per episode, or the report says `no presses detected`.

---

## 9. Known Limitations

- **No raw controller IMU.** The SDK exposes 6DoF pose for the controllers; acceleration data exists only for body joints and motion trackers. Velocity can be derived from pose afterwards.
- **Open-loop thumb:** the thumb micro servo reports no position, so its logged angle is the commanded one.
- **Headset sleep** disrupts the connection (see section 3).

---

## 10. Troubleshooting

| Symptom | Likely cause / fix |
| :--- | :--- |
| `ConnectionRefusedError` in `laptop_script.py` | Mosquitto is not running: `sudo systemctl enable --now mosquitto`. |
| `OSError: [Errno 104] ECONNRESET` on the ESP32 | Broker only listens on localhost. Check `ss -tlnp \| grep 1883` shows `0.0.0.0:1883`, the firewall allows 1883, and `BROKER_IP` matches the laptop's current IP. |
| `Wi-Fi Internal State Error` on the ESP32 | Press EN to hard-reset; make sure the network is 2.4 GHz. |
| PICO cannot connect to the PC Service | Same network? Correct IP? Firewall open for the PC Service port? Campus networks may block device-to-device traffic; use a phone hotspot or router. |
| `device missing` in the service output | Headset went to sleep or Wi-Fi dropped; wake it and reconnect the app. |
| All input values are zero | Controller asleep or untracked; press its Home button and keep it in view of the headset. |
| `libusb-1.0.so.0` error from `pyrealsense2` | `sudo apt install -y libusb-1.0-0` in the container. |
| `.bag` recording fails | The current `pyrealsense2` records `.db3` files; make sure the filename ends in `.db3`. |
| `main.py` prints "travel crosses the 0/4095 wrap" | A zero position is too high for the configured `LIMIT_DEG`; re-run `set_zero.py` at a lower zero or lower `LIMIT_DEG`. |
| Servos stutter / return to zero repeatedly | Watch the Thonny shell for `INACTIVE`, `lag`, or `stale dropped` lines (network lag). Use a dedicated router or hotspot. |
| Servos stuck in wheel mode after an old test script | Run a position-mode script, or write register 33 = 0 on each servo. |
