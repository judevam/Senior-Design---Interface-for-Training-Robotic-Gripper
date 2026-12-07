# spin_test2.py - per-servo endless spool / unspool in wheel mode.
#   1 / 2 / 3     = spool that servo endlessly
#   u1 / u2 / u3  = unspool that servo endlessly
#   s1 / s2 / s3  = stop that servo
#   s             = stop all servos
#   q             = stop everything, restore position mode, quit
from sts import STSBus

IDS = [1, 2, 3]
DIRECTION = {1: 1, 2: 1, 3: 1}   # sign that SPOOLS (all three spooled correctly earlier)
SPEED = 250                      # steps/s (4096 = 1 rev/s). Keep it low
ACC = 10                         # 0-254, low = gentle ramp

REG_MODE = 33                    # 0 = position, 1 = continuous speed
REG_ACC = 41
REG_SPEED = 46                   # goal speed, bit 15 = direction

bus = STSBus(uart_id=2, tx=17, rx=16)

def set_speed(sid, speed):
    v = abs(int(speed)) & 0x7FFF
    if speed < 0:
        v |= 0x8000
    bus.write(sid, REG_SPEED, [v & 0xFF, v >> 8])

def position_mode(sid):
    set_speed(sid, 0)
    pos = bus.read_pos(sid)
    bus.write(sid, REG_MODE, [0])
    if pos is not None:
        bus.move(sid, pos % 4096, 200, 10)

print("Bus scan:", [i for i in IDS if bus.ping(i)])
for sid in IDS:
    bus.write(sid, REG_ACC, [ACC])
    bus.write(sid, REG_MODE, [1])
    set_speed(sid, 0)

state = {sid: "stopped" for sid in IDS}

print("\n  1/2/3     = spool endlessly")
print("  u1/u2/u3  = unspool endlessly")
print("  s1/s2/s3  = stop that servo")
print("  s         = stop all")
print("  q         = quit\n")

try:
    while True:
        cmd = input("servo> ").strip().lower()
        if cmd == "q":
            break
        elif cmd == "s":
            for sid in IDS:
                set_speed(sid, 0)
                state[sid] = "stopped"
            print("All stopped")
        elif len(cmd) == 2 and cmd[0] in "us" and cmd[1] in "123":
            sid = int(cmd[1])
            if cmd[0] == "u":
                set_speed(sid, -SPEED * DIRECTION[sid])
                state[sid] = "unspooling"
            else:
                set_speed(sid, 0)
                state[sid] = "stopped"
            print("Servo", sid, state[sid])
        elif cmd in ("1", "2", "3"):
            sid = int(cmd)
            set_speed(sid, SPEED * DIRECTION[sid])
            state[sid] = "spooling"
            print("Servo", sid, state[sid])
        else:
            print("Try 1, u1, s1, s or q")
            continue
        print("   ", state)
finally:
    for sid in IDS:
        position_mode(sid)
    for sid in IDS:
        bus.torque(sid, False)
    print("Stopped, back in position mode, torque off.")
