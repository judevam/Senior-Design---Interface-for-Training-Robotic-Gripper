import argparse, sys, os, select, termios, tty, time, json, socket, threading, csv
import numpy as np
import cv2
import pyrealsense2 as rs
import xrobotoolkit_sdk as xrt
import paho.mqtt.client as mqtt

parser = argparse.ArgumentParser()
parser.add_argument("--task", default="", help="task description saved with every episode")
args = parser.parse_args()
TASK = args.task

SEND_HZ = 60
OUT_DIR = os.path.expanduser("~/episodes")
TOGGLE_KEY = " "                       # press this key in the script's terminal to start/stop recording
JOYSTICK_TOGGLE = False                # True = the right joystick click ALSO starts/stops recording
TOGGLE = "get_right_axis_click"        # joystick input used when JOYSTICK_TOGGLE is True
TOGGLE_COOLDOWN_S = 1.5                # ignore extra presses right after a toggle (camera startup, key repeat)
CAM_W, CAM_H, CAM_FPS = 640, 480, 30
SAVE_BAG = True                        # full RealSense recording (.db3)
SAVE_MP4 = True                        # color video
SAVE_DEPTH_PNG = True                  # per-frame 16-bit depth images
TS_FORMAT = "%Y-%m-%d_%H-%M-%S"        # timestamp used in every folder and file name
RUN_LATENCY = True                     # analyze latency automatically when an episode stops
WRITE_SUMMARY = True                   # also append every episode to ~/episodes/latency_summary.csv
RUN_ALIGN = True                       # write aligned_<ts>.csv (one row per camera frame)

CONTROL_HEADER = ["t_ns", "sdk_ts_ns", "trigger", "grip", "axis_x", "axis_y", "A", "B",
                  "ctrl_x", "ctrl_y", "ctrl_z", "ctrl_qx", "ctrl_qy", "ctrl_qz", "ctrl_qw",
                  "head_x", "head_y", "head_z", "head_qx", "head_qy", "head_qz", "head_qw",
                  "sent_t"]
STATE_HEADER = ["t_ns", "esp_ms", "pos1", "pos2", "pos3", "goal1", "goal2", "goal3",
                "thumb_deg", "profile"]
CAMERA_HEADER = ["frame_no", "depth_cam_ts_ms", "color_cam_ts_ms", "host_arrival_ns",
                 "depth_file"]
LATENCY_HEADER = ["input", "presses_found",
                  "goal_lag_median_ms", "goal_lag_min_ms", "goal_lag_max_ms", "goal_n",
                  "move_lag_median_ms", "move_lag_min_ms", "move_lag_max_ms", "move_n"]
ALIGN_HEADER = ["video_frame", "frame_no", "t_ms", "t_rel_s", "depth_file",
                "trigger", "grip", "axis_x", "axis_y", "A", "B",
                "ctrl_x", "ctrl_y", "ctrl_z", "ctrl_qx", "ctrl_qy", "ctrl_qz", "ctrl_qw",
                "head_x", "head_y", "head_z", "head_qx", "head_qy", "head_qz", "head_qw",
                "pos1", "pos2", "pos3", "goal1", "goal2", "goal3", "thumb_deg", "profile"]

robot_info = {}                        # calibration published by the ESP32 (gripper/info), if present

# ---------------------------------------------------------------- keyboard
class KeyReader:
    """Reads single key presses from the terminal without waiting for Enter."""
    def __init__(self):
        self.ok = False
        self.old = None
        try:
            if sys.stdin.isatty():
                self.fd = sys.stdin.fileno()
                self.old = termios.tcgetattr(self.fd)
                tty.setcbreak(self.fd)          # keeps Ctrl+C working
                self.ok = True
        except Exception as e:
            print("Keyboard input not available:", e)

    def read(self):
        if not self.ok:
            return ""
        out = ""
        while select.select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 64)
            if not data:
                break
            out += data.decode(errors="ignore")
        return out

    def close(self):
        if self.ok and self.old is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.ok = False

# ---------------------------------------------------------------- latency analysis
def _first_change(times, vals, t_on, thresh, window=2500):
    m = (times >= t_on - 200) & (times <= t_on + window)
    tt, vv = times[m], vals[m]
    if len(tt) < 3:
        return None
    pre = vv[tt < t_on]
    base = np.median(pre) if len(pre) else vv[0]
    idx = np.where(np.abs(vv - base) > thresh)[0]
    return None if len(idx) == 0 else tt[idx[0]] - t_on

def _onsets(t, x, lo, hi):
    out, armed = [], True
    for i, v in enumerate(x):
        if v < lo:
            armed = True
        elif armed and v > hi:
            out.append(t[i])
            armed = False
    return out

def _stats(x):
    if not x:
        return ["", "", "", 0]
    a = np.array(x)
    return [int(round(np.median(a))), int(round(a.min())), int(round(a.max())), len(a)]

def analyze_episode(ep_dir, ts):
    """Reads the episode's CSVs, writes latency_<ts>.csv, returns (rows, short summary)."""
    def load(prefix):
        with open(os.path.join(ep_dir, "%s_%s.csv" % (prefix, ts))) as f:
            return list(csv.DictReader(f))
    ctrl, state = load("control"), load("state")
    if len(ctrl) < 10:
        return None, "no control data"
    if len(state) < 3:
        return None, "no servo state data (is the ESP32 running the new main.py?)"

    t = np.array([float(r["t_ns"]) for r in ctrl]) / 1e6          # ms

    def state_col(col):
        rows = [r for r in state if r.get(col) not in ("", "None", None)]
        return (np.array([float(r["t_ns"]) for r in rows]) / 1e6,
                np.array([float(r[col]) for r in rows]))

    inputs = [("joystick_down", "axis_y", 1, -1),
              ("trigger", "trigger", 2, 1),
              ("grip", "grip", 3, 1)]
    out, all_goal, all_pos, n_press = [], [], [], 0
    for label, col, servo, sign in inputs:
        x = sign * np.array([float(r[col]) for r in ctrl])
        on = _onsets(t, x, 0.1, 0.3)
        st, pos = state_col("pos%d" % servo)
        gt, goal = state_col("goal%d" % servo)
        if len(st) < 3 or len(gt) < 3:
            out.append([label, len(on), "", "", "", 0, "", "", "", 0])
            continue
        gl = [v for v in (_first_change(gt, goal, o, 30) for o in on) if v is not None]
        pl = [v for v in (_first_change(st, pos, o, 30) for o in on) if v is not None]
        all_goal += gl
        all_pos += pl
        n_press += len(on)
        out.append([label, len(on), *_stats(gl), *_stats(pl)])

    ax = np.array([float(r["axis_x"]) for r in ctrl])
    on = _onsets(t, np.abs(ax), 0.3, 0.6)
    tt, thumb = state_col("thumb_deg")
    tl = ([v for v in (_first_change(tt, thumb, o, 2, 1500) for o in on) if v is not None]
          if len(tt) >= 3 else [])
    out.append(["thumb_flick", len(on), *_stats(tl), "", "", "", 0])
    out.append(["spool_inputs_combined", n_press, *_stats(all_goal), *_stats(all_pos)])

    with open(os.path.join(ep_dir, "latency_%s.csv" % ts), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(LATENCY_HEADER)
        w.writerows(out)

    if WRITE_SUMMARY:
        summary_path = os.path.join(OUT_DIR, "latency_summary.csv")
        new = not os.path.exists(summary_path)
        t_struct = time.strptime(ts, TS_FORMAT)
        date_str = time.strftime("%Y-%m-%d", t_struct)
        time_str = time.strftime("%H:%M:%S", t_struct)
        with open(summary_path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["episode", "date", "time"] + LATENCY_HEADER)
            for row in out:
                w.writerow(["ep_" + ts, date_str, time_str] + row)

    comb = out[-1]
    if comb[5]:
        short = "command %s ms" % comb[2]
        if comb[9]:
            short += ", servo moving %s ms" % comb[6]
        short += " (n=%d)" % comb[5]
    else:
        short = "no presses detected (squeeze each input a few times)"
    return out, short

# ---------------------------------------------------------------- alignment
def _nearest(t, g):
    i = np.clip(np.searchsorted(t, g), 1, len(t) - 1)
    return np.where(g - t[i - 1] < t[i] - g, i - 1, i)

def align_episode(ep_dir, ts):
    """One row per camera frame: controller, inputs and servo data aligned to the frame time."""
    def load(prefix):
        with open(os.path.join(ep_dir, "%s_%s.csv" % (prefix, ts))) as f:
            return list(csv.DictReader(f))
    cam, ctrl, state = load("camera"), load("control"), load("state")
    need = ("pos1", "pos2", "pos3", "goal1", "goal2", "goal3", "thumb_deg")
    state = [r for r in state if all(r.get(k) not in ("", "None", None) for k in need)]
    if len(cam) < 2 or len(ctrl) < 10 or len(state) < 3:
        return 0, "not enough data to align (is the ESP32 running the new main.py?)"

    def col(rows, key):
        return np.array([float(r[key]) for r in rows])

    g_all = col(cam, "depth_cam_ts_ms")                   # camera capture time, ms since epoch
    frame_no = col(cam, "frame_no").astype(int)
    gaps = int(np.sum(np.diff(frame_no) > 1))
    tc = col(ctrl, "t_ns") / 1e6
    tsx = col(state, "t_ns") / 1e6
    lo, hi = max(tc[0], tsx[0]), min(tc[-1], tsx[-1])
    keep = np.where((g_all >= lo) & (g_all <= hi))[0]
    if len(keep) == 0:
        return 0, "no camera frames overlap the controller/servo data"
    g = g_all[keep]

    lin_c = {k: np.interp(g, tc, col(ctrl, k)) for k in
             ("trigger", "grip", "axis_x", "axis_y", "ctrl_x", "ctrl_y", "ctrl_z",
              "head_x", "head_y", "head_z")}
    nn_c = _nearest(tc, g)
    near_c = {k: col(ctrl, k)[nn_c] for k in
              ("A", "B", "ctrl_qx", "ctrl_qy", "ctrl_qz", "ctrl_qw",
               "head_qx", "head_qy", "head_qz", "head_qw")}
    lin_s = {k: np.interp(g, tsx, col(state, k)) for k in need}
    prof = [state[j]["profile"] for j in _nearest(tsx, g)]

    path = os.path.join(ep_dir, "aligned_%s.csv" % ts)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(ALIGN_HEADER)
        for n, i in enumerate(keep):
            row = [int(i), int(frame_no[i]), "%.3f" % g[n], "%.4f" % ((g[n] - g[0]) / 1000.0),
                   cam[i]["depth_file"]]
            row += [lin_c[k][n] for k in ("trigger", "grip", "axis_x", "axis_y")]
            row += [int(near_c["A"][n]), int(near_c["B"][n])]
            row += [lin_c[k][n] for k in ("ctrl_x", "ctrl_y", "ctrl_z")]
            row += [near_c[k][n] for k in ("ctrl_qx", "ctrl_qy", "ctrl_qz", "ctrl_qw")]
            row += [lin_c[k][n] for k in ("head_x", "head_y", "head_z")]
            row += [near_c[k][n] for k in ("head_qx", "head_qy", "head_qz", "head_qw")]
            row += [lin_s[k][n] for k in ("pos1", "pos2", "pos3", "goal1", "goal2", "goal3",
                                          "thumb_deg")]
            row.append(prof[n])
            w.writerow(row)
    info = "%d frames -> aligned_%s.csv" % (len(keep), ts)
    if gaps:
        info += " (WARNING: %d gap(s) in camera frame numbers, frames were dropped)" % gaps
    return len(keep), info

# ---------------------------------------------------------------- recorder
class Recorder:
    def __init__(self):
        self.lock = threading.Lock()
        self.active = False
        self.files, self.writers, self.video = {}, {}, None
        self.dir, self.ts = None, None

    def begin(self, ts, depth_scale):
        with self.lock:
            self.ts = ts
            self.dir = os.path.join(OUT_DIR, "ep_" + ts)
            os.makedirs(self.dir, exist_ok=True)
            if SAVE_DEPTH_PNG:
                os.makedirs(os.path.join(self.dir, "depth_" + ts), exist_ok=True)
            for name, header in (("control", CONTROL_HEADER), ("state", STATE_HEADER),
                                 ("camera", CAMERA_HEADER)):
                f = open(os.path.join(self.dir, "%s_%s.csv" % (name, ts)), "w", newline="")
                w = csv.writer(f)
                w.writerow(header)
                self.files[name], self.writers[name] = f, w
            if SAVE_MP4:
                self.video = cv2.VideoWriter(os.path.join(self.dir, "camera_%s.mp4" % ts),
                                             cv2.VideoWriter_fourcc(*"mp4v"),
                                             CAM_FPS, (CAM_W, CAM_H))
            with open(os.path.join(self.dir, "meta_%s.json" % ts), "w") as f:
                json.dump({"task": TASK,
                           "clock": "time.time_ns() on the laptop (Unix epoch)",
                           "camera_ts": "RealSense global_time, ms since epoch",
                           "depth": "16-bit PNG in depth_<ts>/, aligned to color; "
                                    "meters = pixel * depth_scale",
                           "depth_scale": depth_scale,
                           "bag": "realsense_<ts>.db3: raw color + depth (RealSense "
                                  "ROS2/rosbag2 format), open with realsense-viewer "
                                  "or pyrealsense2",
                           "latency": "latency_<ts>.csv: delay from controller input to "
                                      "commanded servo goal / servo motion, +-50 ms",
                           "aligned": "aligned_<ts>.csv: one row per camera frame; video_frame "
                                      "= frame index in camera_<ts>.mp4; pose columns are "
                                      "[x,y,z,qx,qy,qz,qw] in the PICO tracking frame (quaternion "
                                      "order assumed, not verified); pos*/goal* are servo steps "
                                      "(deg from zero = (pos - zero_steps) / steps_per_deg * sign)",
                           "state_timestamps": "servo state is stamped when it reaches the laptop, "
                                               "so it trails the true position by the Wi-Fi/MQTT delay",
                           "robot": robot_info,
                           "resolution": [CAM_W, CAM_H], "fps": CAM_FPS,
                           "start_ns": time.time_ns()}, f, indent=2)
            self.active = True

    def end(self):
        with self.lock:
            self.active = False
            for f in self.files.values():
                f.close()
            if self.video:
                self.video.release()
            self.files, self.writers, self.video = {}, {}, None

    def row(self, name, row):
        with self.lock:
            if self.active:
                self.writers[name].writerow(row)

    def frame(self, color, depth, frame_no, d_ts, c_ts, arrival):
        with self.lock:
            if not self.active:
                return
            fname = ""
            if SAVE_DEPTH_PNG:
                fname = "%06d.png" % frame_no
                cv2.imwrite(os.path.join(self.dir, "depth_" + self.ts, fname), depth,
                            [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if self.video:
                self.video.write(color)
            self.writers["camera"].writerow(
                [frame_no, "%.3f" % d_ts, "%.3f" % c_ts, arrival, fname])

rec = Recorder()
want_rec = threading.Event()      # set = the user wants an episode recording
stop_evt = threading.Event()

def rec_status(state, ep="", err="", info=""):
    """Tell the ESP32 (and so the Thonny shell) what the recorder is doing."""
    try:
        client.publish("gripper/rec",
                       json.dumps({"state": state, "ep": ep, "err": err, "info": info}))
    except Exception:
        pass

def camera_loop():
    align = rs.align(rs.stream.color)
    while not stop_evt.is_set():
        if not want_rec.is_set():
            time.sleep(0.05)
            continue
        ts = time.strftime(TS_FORMAT)
        ep_name = "ep_" + ts
        ep_dir = os.path.join(OUT_DIR, ep_name)
        pipe = rs.pipeline()
        started = False
        ok = False
        try:
            os.makedirs(ep_dir, exist_ok=True)
            cfg = rs.config()
            cfg.enable_stream(rs.stream.color, CAM_W, CAM_H, rs.format.bgr8, CAM_FPS)
            cfg.enable_stream(rs.stream.depth, CAM_W, CAM_H, rs.format.z16, CAM_FPS)
            if SAVE_BAG:
                cfg.enable_record_to_file(os.path.join(ep_dir, "realsense_%s.db3" % ts))
            profile = pipe.start(cfg)
            started = True
            for s in profile.get_device().query_sensors():
                if s.supports(rs.option.global_time_enabled):
                    s.set_option(rs.option.global_time_enabled, 1)
            depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()

            pipe.wait_for_frames(5000)            # wait for the first frame, then go live
            rec.begin(ts, depth_scale)
            print("Recording to", rec.dir)
            rec_status("recording", ep_name)

            while want_rec.is_set() and not stop_evt.is_set():
                try:
                    frames = pipe.wait_for_frames(2000)
                except RuntimeError:
                    continue
                arrival = time.time_ns()
                frames = align.process(frames)
                c, d = frames.get_color_frame(), frames.get_depth_frame()
                if not c or not d:
                    continue
                rec.frame(np.asanyarray(c.get_data()), np.asanyarray(d.get_data()),
                          d.get_frame_number(), d.get_timestamp(), c.get_timestamp(), arrival)
            ok = True
        except Exception as e:
            print("Camera error:", e)
            rec_status("failed", ep_name, str(e)[:60])
            want_rec.clear()
        finally:
            if rec.active:
                rec.end()
            if started:
                try:
                    pipe.stop()                    # finalizes the recording file
                except Exception as e:
                    print("pipe.stop error:", e)
            if ok:
                print("Episode saved:", ep_dir)
                info = ""
                if RUN_LATENCY:
                    try:
                        rows, info = analyze_episode(ep_dir, ts)
                        print("Latency:", info)
                        if rows:
                            print("  saved latency_%s.csv%s" % (
                                ts, " and updated latency_summary.csv" if WRITE_SUMMARY else ""))
                    except Exception as e:
                        info = "analysis failed"
                        print("Latency analysis error:", e)
                if RUN_ALIGN:
                    try:
                        n, ainfo = align_episode(ep_dir, ts)
                        print("Aligned:", ainfo)
                    except Exception as e:
                        print("Alignment error:", e)
                rec_status("stopped", ep_name, info=info)
            else:
                try:
                    os.rmdir(ep_dir)               # remove the folder if nothing was written
                except OSError:
                    pass

def on_state(client, userdata, msg):
    try:
        d = json.loads(msg.payload)
        pos = d.get("pos", [None] * 3)
        goal = d.get("goal", [None] * 3)
        rec.row("state", [time.time_ns(), d.get("t"), *pos, *goal,
                          d.get("thumb"), d.get("prof")])
    except Exception as e:
        print("bad state msg:", e)

def on_info(client, userdata, msg):
    try:
        robot_info.update(json.loads(msg.payload))
    except Exception as e:
        print("bad info msg:", e)

SQUEEZE_NAMES = ["get_right_squeeze", "get_right_grip", "get_right_grip_value"]
squeeze_fn = next((getattr(xrt, n) for n in SQUEEZE_NAMES if hasattr(xrt, n)), None)
if squeeze_fn is None:
    raise SystemExit("No squeeze/grip function found.")
toggle_fn = getattr(xrt, TOGGLE)

try:
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
except AttributeError:
    client = mqtt.Client()
client.on_message = on_state
client.message_callback_add("gripper/info", on_info)
client.connect("localhost", 1883)
try:
    client.socket().setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
except Exception as e:
    print("TCP_NODELAY not set:", e)
client.subscribe([("gripper/state", 0), ("gripper/info", 0)])
client.loop_start()

def stamp():
    return int(time.monotonic() * 1000) & 0x3FFFFFFF

keys = KeyReader()
use_joystick = JOYSTICK_TOGGLE
if not keys.ok:
    use_joystick = True
    print("No keyboard available in this terminal: falling back to the joystick click to start/stop.")

xrt.init()
cam_thread = threading.Thread(target=camera_loop)
cam_thread.start()
print("Task:", TASK if TASK else "(none; pass --task \"description\")")
if keys.ok:
    key_name = "SPACE" if TOGGLE_KEY == " " else repr(TOGGLE_KEY)
    print("Ready. Press %s in THIS terminal to start/stop an episode. Ctrl+C to quit." % key_name)
else:
    print("Ready. Click the right joystick to start/stop an episode. Ctrl+C to quit.")

def toggle_recording(source):
    if want_rec.is_set():
        want_rec.clear()
        print("%s: stopping..." % source)
    else:
        want_rec.set()
        print("%s: starting camera..." % source)
        rec_status("starting")

period = 1 / SEND_HZ
next_t = time.monotonic()
was_press = False
last_toggle = 0.0
try:
    while True:
        t_ns = time.time_ns()
        r = xrt.get_right_trigger()
        g = squeeze_fn()
        x, y = xrt.get_right_axis()
        a = int(bool(xrt.get_A_button()))
        b = int(bool(xrt.get_B_button()))
        sent_t = stamp()
        client.publish("gripper/cmd",
                       json.dumps({"r": r, "g": g, "y": y, "x": x, "a": a, "b": b, "t": sent_t}))

        rec.row("control", [t_ns, xrt.get_time_stamp_ns(), r, g, x, y, a, b,
                            *xrt.get_right_controller_pose(), *xrt.get_headset_pose(), sent_t])

        request, source = False, ""
        if keys.ok and TOGGLE_KEY in keys.read():
            request, source = True, "Key"
        if use_joystick:
            press = bool(toggle_fn())
            if press and not was_press:           # rising edge only
                request, source = True, "Joystick"
            was_press = press

        now = time.monotonic()
        if request and now - last_toggle >= TOGGLE_COOLDOWN_S:
            last_toggle = now
            toggle_recording(source)

        next_t += period
        delay = next_t - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_t = time.monotonic()
except KeyboardInterrupt:
    pass
finally:
    keys.close()                   # restore the terminal
    client.publish("gripper/cmd",
                   json.dumps({"r": 0, "g": 0, "y": 0, "x": 0, "a": 0, "b": 0, "t": stamp()}))
    want_rec.clear()
    stop_evt.set()
    cam_thread.join(15)            # wait so the recording file finishes writing
    time.sleep(0.2)                # let the final status message go out
    client.loop_stop()
    xrt.close()
