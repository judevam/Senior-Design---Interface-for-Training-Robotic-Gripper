print("main.py VERSION: analog-thumbsteps-1")
# main.py - PICO controller -> MQTT -> 3x STS3215 (position mode) + thumb micro servo
#   Joystick DOWN  -> servo 1 absolute position, 0..LIMIT_DEG (up does nothing)
#   Trigger        -> servo 2 absolute position, 0..LIMIT_DEG
#   Squeeze        -> servo 3 absolute position, 0..LIMIT_DEG
#   Joystick RIGHT flick -> thumb one step toward 60, LEFT flick -> one step toward 120
#   Thumb positions: 60 <-> 90 (center) <-> 120. Flicking past an end does nothing.
#   Button A -> slow profile (default), Button B -> fast profile
# Run set_zero.py first (fingers open). Requires zero.json on the board.
import network, json, time
from machine import Pin, PWM, reset
from umqtt.simple import MQTTClient
from sts import STSBus, SYNC_WRITE, BROADCAST, REG_ACC

# ================= CONFIG =================
SSID, PASSWORD = "Tufts_Wireless", ""
BROKER_IP = "10.243.86.150"

IDS = [1, 2, 3]                    # 1 = joystick down, 2 = trigger, 3 = squeeze
LIMIT_DEG = {1: 250, 2: 250, 3: 250}   # angle at full input
SIGN = {1: 1, 2: 1, 3: 1}          # +1 = spooling increases position

# Speed profiles: A = slow (default), B = fast
PROFILES = {
    "A": {"track": 1600, "return": 1400, "acc": 150},
    "B": {"track": 4000, "return": 2000, "acc": 254},
}
DEFAULT_PROFILE = "A"

IN_DEAD = 0.05                     # trigger/squeeze dead zone
STICK_DEAD = 0.15                  # joystick dead zone (servo 1)
SMOOTH_TAU_MS = 20                 # input filter time constant. Lower = less lag, more jitter
MIN_DELTA = 4                      # steps; ignore smaller goal changes (reduces jitter)

# ---- thumb swivel: 3 fixed positions ----
THUMB_PIN = 19
THUMB_POSITIONS = [60, 88, 110]    # index 0 = right end, 1 = center, 2 = left end
THUMB_START_INDEX = 1              # start at 90
THUMB_FLICK_ON = 0.6               # |x| above this = a flick
THUMB_FLICK_OFF = 0.3              # |x| must drop below this before the next flick counts
THUMB_SPEED = 400                  # deg/s the thumb moves between positions (instant = 10000)
THUMB_FLIP = False                 # True swaps which side moves toward 60 vs 120

LOOP_HZ = 100                      # control loop rate
TIMEOUT_MS = 800                   # no fresh message this long -> back to zero
KEEPALIVE_MS = 150                 # servo command resend interval
PING_MS = 10000                    # MQTT ping interval

STALE_MS = 400                     # drop messages later than this vs. best seen
REARM_MS = 200                     # fresh stream required before re-enabling after a timeout
# ==========================================

REG_MODE = 33
REG_SPEED = 46
MASK = 0x3FFFFFFF
HALF = 0x20000000
STEPS = 4096 / 360

# ---------- Servos FIRST ----------
bus = STSBus(uart_id=2, tx=17, rx=16)

class MicroServo:
    def __init__(self, pin, min_us=500, max_us=2400):
        self.pwm = PWM(Pin(pin), freq=50)
        self.min_us, self.max_us = min_us, max_us
    def angle(self, deg):
        deg = max(0, min(180, deg))
        us = self.min_us + (self.max_us - self.min_us) * deg / 180
        self.pwm.duty_u16(int(us * 65535 / 20000))
    def off(self):
        self.pwm.duty_u16(0)

thumb = MicroServo(THUMB_PIN)
thumb_index = THUMB_START_INDEX
thumb_deg = float(THUMB_POSITIONS[thumb_index])     # where the servo is commanded now
thumb.angle(thumb_deg)
flick_armed = False                # becomes True once the stick returns near center

def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

def send_goals(goals, speed, acc):
    params = bytearray([REG_ACC, 7])
    for sid, g in zip(IDS, goals):
        params.append(sid)
        params += bus._move_data(g, speed, acc)
    bus._send(bus._packet(BROADCAST, SYNC_WRITE, params))
    time.sleep_ms(1)

# ---- load and validate the zero points ----
try:
    zero_raw = json.load(open("zero.json"))
    ZERO = {sid: int(zero_raw[str(sid)]) for sid in IDS}
except Exception as e:
    print("NO zero.json (", e, ") - run set_zero.py first. Servos not enabled.")
    raise SystemExit

TRAVEL = {sid: int(SIGN[sid] * LIMIT_DEG[sid] * STEPS) for sid in IDS}
for sid in IDS:
    far = ZERO[sid] + TRAVEL[sid]
    if far < 0 or far > 4095:
        print("Servo", sid, "travel crosses the 0/4095 wrap (zero", ZERO[sid],
              "-> far", far, "). Re-run set_zero.py or lower LIMIT_DEG. Stopping.")
        raise SystemExit

for sid in IDS:
    print("Servo", sid, "OK" if bus.ping(sid) else "NOT FOUND")
    bus.write(sid, REG_SPEED, [0, 0])
    bus.write(sid, REG_MODE, [0])
    bus.torque(sid, True)
zero_goals = [ZERO[s] for s in IDS]
send_goals(zero_goals, 200, 30)
print("Going to zero:", ZERO)

# ---------- Wi-Fi ----------
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
try:
    wlan.config(pm=network.WLAN.PM_NONE)
except Exception as e:
    print("power save not changed:", e)
wlan.connect(SSID, PASSWORD)
t0 = time.ticks_ms()
while not wlan.isconnected():
    if time.ticks_diff(time.ticks_ms(), t0) > 20000:
        reset()
    time.sleep(0.1)
print("Wi-Fi OK", wlan.ifconfig())

# ---------- Inputs -> 0..1 amount ----------
inputs = {"r": 0.0, "g": 0.0, "y": 0.0, "x": 0.0, "a": 0, "b": 0}
profile = DEFAULT_PROFILE

def amount(v, dead):
    v = clamp(v, 0.0, 1.0)
    return 0.0 if v < dead else (v - dead) / (1 - dead)

def amounts():
    return [amount(-inputs["y"], STICK_DEAD),   # joystick down (up gives 0)
            amount(inputs["r"], IN_DEAD),       # trigger
            amount(inputs["g"], IN_DEAD)]       # squeeze

def thumb_flick(x):
    """Edge-detect a left/right flick. Returns -1 (right), +1 (left) or 0."""
    global flick_armed
    if abs(x) < THUMB_FLICK_OFF:
        flick_armed = True
        return 0
    if flick_armed and abs(x) > THUMB_FLICK_ON:
        flick_armed = False
        right = x > 0
        if THUMB_FLIP:
            right = not right
        return -1 if right else 1       # right -> toward 60 (lower index), left -> toward 120
    return 0

# ---------- MQTT ----------
last_msg_ms = time.ticks_ms()
min_skew = None
lag_ms = 0
stale_count = 0
last_report = time.ticks_ms()

def on_msg(topic, msg):
    global last_msg_ms, min_skew, lag_ms, stale_count, profile
    try:
        c = json.loads(msg)
        if "t" in c:
            skew = (time.ticks_ms() - int(c["t"])) & MASK
            if min_skew is None:
                min_skew = skew
            d = (skew - min_skew) & MASK
            if d > HALF:
                min_skew = skew
                d = 0
            lag_ms = d
            if lag_ms > STALE_MS:
                stale_count += 1
                return
        inputs["r"] = float(c["r"])
        inputs["g"] = float(c["g"])
        inputs["y"] = float(c["y"])
        inputs["x"] = float(c.get("x", 0.0))
        a = int(c.get("a", 0))
        b = int(c.get("b", 0))
        new = profile
        if b:                              # B wins if both are pressed
            new = "B"
        elif a:
            new = "A"
        if new != profile:
            profile = new
            print("SPEED PROFILE:", profile, PROFILES[profile])
        last_msg_ms = time.ticks_ms()
    except Exception as e:
        print("bad msg:", e)

client = MQTTClient("gripper-esp32", BROKER_IP, keepalive=30)
client.set_callback(on_msg)
client.connect()
try:                                       # send small packets immediately (lower latency)
    import socket
    client.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
except Exception as e:
    print("TCP_NODELAY not set:", e)
client.subscribe(b"gripper/cmd")
print("MQTT OK")

# ---------- Main loop ----------
period_ms = 1000 // LOOP_HZ
smooth = [0.0] * len(IDS)          # filtered 0..1 amounts
last_goals = list(zero_goals)
last_cfg = (200, 30)               # (speed, acc) last sent
last_tx_ms = time.ticks_ms()
last_loop = time.ticks_ms()
last_ping = time.ticks_ms()
stalled = True
rearm_at = None
was_active = False

try:
    while True:
        start = time.ticks_ms()
        dt_ms = clamp(time.ticks_diff(start, last_loop), 1, 100)
        dt = dt_ms / 1000
        last_loop = start
        prof = PROFILES[profile]

        if time.ticks_diff(start, last_ping) >= PING_MS:
            last_ping = start
            try:
                client.ping()
            except OSError:
                print("ping failed - resetting")
                send_goals(zero_goals, prof["return"], prof["acc"])
                reset()

        try:
            for _ in range(50):          # drain queue; the newest message wins
                client.check_msg()
        except OSError:
            print("MQTT connection lost - resetting")
            send_goals(zero_goals, prof["return"], prof["acc"])
            reset()

        prof = PROFILES[profile]         # profile may have changed from a message

        alive = time.ticks_diff(start, last_msg_ms) <= TIMEOUT_MS
        if not alive:
            stalled = True
            rearm_at = None
        elif stalled:
            if rearm_at is None:
                rearm_at = time.ticks_add(start, REARM_MS)
            elif time.ticks_diff(start, rearm_at) >= 0:
                stalled = False
                rearm_at = None
        active = alive and not stalled
        if active != was_active:
            print("ACTIVE" if active else "INACTIVE (-> zero)", "lag", lag_ms, "ms")
            was_active = active

        if active:
            target = amounts()
            speed = prof["track"]
            alpha = dt_ms / (SMOOTH_TAU_MS + dt_ms)     # time-based filter
            for i in range(len(IDS)):
                smooth[i] += alpha * (target[i] - smooth[i])
        else:
            smooth = [0.0] * len(IDS)    # link stalled: back to zero
            speed = prof["return"]
        acc = prof["acc"]

        goals = [ZERO[sid] + int(smooth[i] * TRAVEL[sid]) for i, sid in enumerate(IDS)]

        moved = any(abs(goals[i] - last_goals[i]) >= MIN_DELTA for i in range(len(IDS)))
        if moved or (speed, acc) != last_cfg or time.ticks_diff(start, last_tx_ms) >= KEEPALIVE_MS:
            send_goals(goals, speed, acc)
            last_goals, last_cfg = goals, (speed, acc)
            last_tx_ms = start

        # Thumb: flick left/right steps between fixed positions; ends do nothing
        if active:
            step = thumb_flick(inputs["x"])
            if step:
                new_index = clamp(thumb_index + step, 0, len(THUMB_POSITIONS) - 1)
                if new_index != thumb_index:
                    thumb_index = new_index
                    print("THUMB ->", THUMB_POSITIONS[thumb_index])
            goal_deg = THUMB_POSITIONS[thumb_index]
            max_move = THUMB_SPEED * dt
            thumb_deg += clamp(goal_deg - thumb_deg, -max_move, max_move)
            thumb.angle(thumb_deg)
        else:
            flick_armed = False          # stick must return near center before a flick counts

        if time.ticks_diff(start, last_report) >= 2000:
            last_report = start
            print("profile", profile, "deg:", [int(a * LIMIT_DEG[s]) for a, s in zip(smooth, IDS)],
                  "thumb:", int(thumb_deg))
            if stale_count or lag_ms > 100:
                print("lag %d ms, stale dropped: %d" % (lag_ms, stale_count))

        elapsed = time.ticks_diff(time.ticks_ms(), start)
        if elapsed < period_ms:
            time.sleep_ms(period_ms - elapsed)

except KeyboardInterrupt:
    pass
finally:
    try:
        send_goals(zero_goals, 1000, 150)
        time.sleep(2)
        for sid in IDS:
            bus.torque(sid, False)
    except Exception:
        pass
    thumb.off()
    print("Stopped, returned to zero, torque off.")
