import time, json, os, socket, threading, csv
import numpy as np
import cv2
import pyrealsense2 as rs
import xrobotoolkit_sdk as xrt
import paho.mqtt.client as mqtt

SEND_HZ = 60
OUT_DIR = os.path.expanduser("~/episodes")
TOGGLE = "get_right_axis_click"        # click the right joystick to start/stop an episode
CAM_W, CAM_H, CAM_FPS = 640, 480, 30
SAVE_BAG = True                        # full RealSense recording (.db3)
SAVE_MP4 = True                        # color video
SAVE_DEPTH_PNG = True                  # per-frame 16-bit depth images
TS_FORMAT = "%Y-%m-%d_%H-%M-%S"        # timestamp used in every folder and file name
RUN_LATENCY = True                     # analyze latency automatically when an episode stops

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

    summary_path = os.path.join(OUT_DIR, "latency_summary.csv")
    new = not os.path.exists(summary_path)
    with open(summary_path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["episode"] + LATENCY_HEADER)
        for row in out:
            w.writerow(["ep_" + ts] + row)

    comb = out[-1]
    if comb[5]:
        short = "command %s ms" % comb[2]
        if comb[9]:
            short += ", servo moving %s ms" % comb[6]
        short += " (n=%d)" % comb[5]
    else:
        short = "no presses detected (squeeze each input a few times)"
    return out, short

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
                json.dump({"clock": "time.time_ns() on the laptop (Unix epoch)",
                           "camera_ts": "RealSense global_time, ms since epoch",
                           "depth": "16-bit PNG in depth_<ts>/, aligned to color; "
                                    "meters = pixel * depth_scale",
                           "depth_scale": depth_scale,
                           "bag": "realsense_<ts>.db3: raw color + depth (RealSense "
                                  "ROS2/rosbag2 format), open with realsense-viewer "
                                  "or pyrealsense2",
                           "latency": "latency_<ts>.csv: delay from controller input to "
                                      "commanded servo goal / servo motion, +-50 ms "
                                      "(state is logged at 20 Hz)",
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
                            [cv2.IM
