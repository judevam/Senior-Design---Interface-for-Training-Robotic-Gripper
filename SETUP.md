# Senior Design Robotics Teleoperation Setup Guide

This guide covers setting up the host environment, VR headset streaming pipeline, and microcontroller firmware to teleoperate the Unitree Dex3-1 robotic hand replica using a PICO 4 Ultra VR headset and an ESP32.

---

## 1. Prerequisites & Software Installation

### Host Operating System (CachyOS / Arch-based vs. Ubuntu)
- **If your host machine runs CachyOS (or another non-Ubuntu Linux distro):** You must run the XR Robotics service inside an Ubuntu 22.04 container via **Distrobox**, as the precompiled binaries and dependencies target Ubuntu.
- **If your host machine already runs Ubuntu 22.04 natively:** You can skip all `distrobox enter xr` steps below and run the commands directly in your standard terminal.

### XR Robotics Repositories
Ensure the following repositories and applications from the official [XR-Robotics GitHub organization](https://github.com/XR-Robotics) are installed on your host machine/container and PICO 4 Ultra:
1. **Host PC Service & SDK:** Install `roboticsservice` and the Python SDK from [XR-Robotics/XRoboToolkit-PC-Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) and [XR-Robotics/XRoboToolkit-PC-Service-Pybind](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind).
2. **PICO 4 VR Application:** Install the XR Robotics APK onto the PICO 4 headset from [XR-Robotics/XRoboToolkit-Unity-Client](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client).
3. **Microcontroller IDE:** [Thonny](https://thonny.org/) installed on the host machine to flash and run MicroPython on the Cytron Robo ESP32.

---

## 2. Host Machine Terminal Setup

You will need **three separate terminal sessions** running concurrently on your host PC.

### Terminal 1: Start the XR Robotics Service
Enter your Ubuntu Distrobox container, navigate to the installed service directory, and launch the background service that bridges the PICO 4 telemetry to your PC:

```bash
distrobox enter xr
cd /opt/apps/roboticsservice
bash runService.sh
```

### Terminal 2: Run the Telemetry Forwarding Script
Open a second terminal inside the Ubuntu container to run `laptop_script.py`, which receives tracking/controller inputs from the PICO 4 and publishes them over MQTT to the ESP32:

```bash
distrobox enter xr
source ~/xr310/bin/activate.fish
python ~/PATH_TO_laptop_script.py
```
*(Replace `~/PATH_TO_laptop_script.py` with the actual path to your script.)*
*(activate.fish is necessary for devices that do not natively run python in the terminal. In my case, terminal runs fish so activation was necessary.)*


### Terminal 3: Verify Python Environment (Optional / Diagnostics)
If you need a third container terminal to run helper scripts or verify that your Fish shell is resolving the correct virtual environment Python binary rather than the system Python:

```bash
distrobox enter xr
source ~/xr310/bin/activate.fish
which python
```
Confirm that `which python` outputs `~/xr310/bin/python`.

---

## 3. PICO 4 Ultra Headset Configuration

1. Connect the **PICO 4** to the **exact same Wi-Fi network** as your host laptop.
2. Find your laptop's local IPv4 address (e.g., run `ip a` in your terminal and check `wlan0`).
3. Launch the **XR Robotics Toolkit** app on the PICO 4.
4. **Top Right (`PC Service` field):** Enter your host laptop's local IP address.
5. **Bottom Left (Tracking & Streaming toggles):** Ensure all of the following are selected:
  - **Head** tracking
  - **Controller** tracking
  - **Hand** tracking
  - **Send Data**
  - **Control**
6. **Bottom Right (Status indicator):** Confirm that the status displays **PC Connection Established**.

---

## 4. Servo Zero-Position Calibration

Before running the main teleoperation loop, tension the tendon cables and record the resting zero positions of the servo motors:

1. Connect your **Cytron Robo ESP32** to your laptop via USB and open **Thonny**.
2. Open and run `spool_adjust.py` to adjust the spools until there is no slack on the string while keeping the fingers at their natural resting position.
3. Open and run `set_zero.py` to save the current positions of the servo motors as the zero position. This will save the locations as a `.json` file.

---

## 5. ESP32 Firmware Setup & Execution

1. Open `main.py` in the **Thonny** editor.
2. Update the network and MQTT broker configuration variables at the top of `main.py` to match your current setup:
  - `SSID`: Your Wi-Fi network name (must match the laptop and PICO 4)
  - `PASSWORD`: Your Wi-Fi password
  - `BROKER_IP`: Your host laptop's local IP address
3. Click **Run** (or press `F5`) in Thonny to execute `main.py` on the ESP32.
4. Once connected to Wi-Fi and the MQTT broker, moving the PICO 4 controllers and pulling the triggers will proportionally actuate the servos on the robotic gripper.
5. If running the ESP32 wirelessly from the computer is desired, load `main.py`, `set_zero.py`, and the `.json` file onto the ESP32, and ensure that `main.py` runs on boot.

---

## 6. How to Use & Controller Mapping

All controller inputs map **analog inputs directly to absolute servo positions**—meaning the amount a finger retracts is directly proportional to how far you press or pull the corresponding trigger or joystick.

| PICO 4 Controller Input | Gripper Action | Behavior |
| :--- | :--- | :--- |
| **Joystick (Pull Down)** | **Thumb Flexion (Retract)** | Pull down proportionally to curl/retract the thumb; release to return to resting position. |
| **Joystick (Left / Right)** | **Thumb Swivel (Abduction)** | Toggle left or right to proportionally swivel the thumb base's presets (left, center, right). |
| **Index Trigger** | **Index Finger Flexion** | Squeeze proportionally to retract the index finger; release to extend. |
| **Grip Trigger (Middle Finger)** | **Third Finger Flexion** | Squeeze proportionally to retract the third finger; release to extend. |
