# set_zero.py - saves each servo's open position to zero.json on the ESP32
import json, time
from sts import STSBus

IDS = [1, 2, 3]
LIMIT_DEG = 200            # must match main.py
SIGN = {1: 1, 2: 1, 3: 1}  # +1 = spooling increases the position (same as your tests)

REG_MODE, REG_SPEED = 33, 46
STEPS = 4096 / 360

bus = STSBus(uart_id=2, tx=17, rx=16)

def read(sid):
    for _ in range(5):
        p = bus.read_pos(sid)
        if p is not None:
            return p
    return None

for sid in IDS:
    print("Servo", sid, "OK" if bus.ping(sid) else "NOT FOUND")
    bus.write(sid, REG_SPEED, [0, 0])
    bus.write(sid, REG_MODE, [0])      # position mode
    bus.torque(sid, False)             # limp, so you can turn the spools by hand

print("\nTurn each spool by hand to the OPEN position (cable slack).")
print("Enter = refresh   s = save   q = quit without saving\n")

while True:
    pos = {sid: read(sid) for sid in IDS}
    print("Positions:", pos)
    for sid, p in pos.items():
        if p is None:
            continue
        end = p + SIGN[sid] * LIMIT_DEG * STEPS
        if end > 4095 or end < 0:
            print("  Servo", sid, "WARNING: zero + %d deg crosses the 0/4095 wrap." % LIMIT_DEG,
                  "Turn the spool by hand to a different open position")
    cmd = input("> ").strip().lower()
    if cmd == "q":
        break
    if cmd == "s":
        if any(p is None for p in pos.values()):
            print("Could not read all servos, not saved")
            continue
        json.dump({str(k): v for k, v in pos.items()}, open("zero.json", "w"))
        print("Saved zero.json:", pos)
        break
