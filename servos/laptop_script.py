
import time, json, socket
import xrobotoolkit_sdk as xrt
import paho.mqtt.client as mqtt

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

xrt.init()
trig_down = False
t0 = time.time()
try:
    while True:
        r = xrt.get_right_trigger()
        g = squeeze_fn()
        x, y = xrt.get_right_axis()
        t = int(time.monotonic() * 1000) & 0x3FFFFFFF
        client.publish("gripper/cmd",
                       json.dumps({"r": r, "g": g, "y": y, "x": x, "t": t}))
        time.sleep(1/30)
finally:
    client.publish("gripper/cmd",
                   json.dumps({"r": 0, "g": 0, "y": 0, "x": 0,
                               "t": int(time.monotonic() * 1000) & 0x3FFFFFFF}))
    xrt.close()
