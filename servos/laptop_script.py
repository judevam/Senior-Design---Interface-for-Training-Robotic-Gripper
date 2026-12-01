import time, json, socket
import xrobotoolkit_sdk as xrt
import paho.mqtt.client as mqtt

SEND_HZ = 60

SQUEEZE_NAMES = ["get_right_squeeze", "get_right_grip", "get_right_grip_value"]
squeeze_fn = next((getattr(xrt, n) for n in SQUEEZE_NAMES if hasattr(xrt, n)), None)
if squeeze_fn is None:
    raise SystemExit("No squeeze/grip function found.")

try:
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
except AttributeError:
    client = mqtt.Client()
client.connect("localhost", 1883)
try:
    client.socket().setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
except Exception as e:
    print("TCP_NODELAY not set:", e)
client.loop_start()

def stamp():
    return int(time.monotonic() * 1000) & 0x3FFFFFFF

xrt.init()
period = 1 / SEND_HZ
next_t = time.monotonic()
try:
    while True:
        r = xrt.get_right_trigger()
        g = squeeze_fn()
        x, y = xrt.get_right_axis()
        a = int(bool(xrt.get_A_button()))
        b = int(bool(xrt.get_B_button()))
        client.publish("gripper/cmd",
                       json.dumps({"r": r, "g": g, "y": y, "x": x, "a": a, "b": b, "t": stamp()}))
        next_t += period                      # fixed-rate schedule, no drift
        delay = next_t - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_t = time.monotonic()
finally:
    client.publish("gripper/cmd",
                   json.dumps({"r": 0, "g": 0, "y": 0, "x": 0, "a": 0, "b": 0, "t": stamp()}))
    xrt.close()
