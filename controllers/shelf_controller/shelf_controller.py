"""
shelf_controller.py  -  the vending machine's own "PLC".

Hardware on each machine (see protos/VendingMachine.proto):
  rfid_reader     Receiver  ch20   short-range RFID reader (robot's tag emitter range = 1.2 m)
  shelf_reply     Emitter   ch21   reply to the robot
  fleet_request   Emitter   ch1    DISPENSE_REQUEST to the fleet actuator
  pressure_plate  TouchSensor      steel plate in the cave floor (robot must be ON it)
  status_lamp     LED              1=red idle, 2=green robot on plate, 3=amber dispensing, 4=blue take item
  plate_lamp      LED              1=red empty, 2=green load detected
  hatchLeft/hatchRight (own PROTO fields) the overhead hatch doors the product drops through

Pickup rule: the machine only ACKs a robot, and only dispenses, while the
pressure plate reports a load AND the robot's RFID tag has been read.
The machine is a Supervisor ONLY so it can slide its own hatch doors
(its own actuators) - it never looks at the robot's position.
"""
from controller import Supervisor
import json

TIME_STEP = 16
PLATE_DEBOUNCE_S = 0.30      # plate must stay pressed this long (rejects bounce)
HATCH_TRAVEL = 0.25          # m each door slides
HATCH_SPEED = 0.5            # m/s
HATCH_OPEN_FOR_S = 3.0       # hatch stays open this long after authorizing
HATCH_X = {"HATCH_L": -0.115, "HATCH_R": 0.115}

RED, GREEN, AMBER, BLUE = 1, 2, 3, 4


def send_json(emitter, payload):
    emitter.send(json.dumps(payload).encode("utf-8"))


robot = Supervisor()
shelf_id = (robot.getCustomData() or robot.getName().rsplit("_", 1)[-1]).strip().upper()[:1]
reader = robot.getDevice("rfid_reader")
reply = robot.getDevice("shelf_reply")
fleet = robot.getDevice("fleet_request")
plate = robot.getDevice("pressure_plate")
status_lamp = robot.getDevice("status_lamp")
plate_lamp = robot.getDevice("plate_lamp")
reader.enable(TIME_STEP)
plate.enable(TIME_STEP)

me = robot.getSelf()
doors = {"HATCH_L": me.getField("hatchLeft"), "HATCH_R": me.getField("hatchRight")}
hatch_open = 0.0          # 0 closed .. HATCH_TRAVEL open
hatch_target = 0.0
hatch_close_at = None

print(f"[shelf {shelf_id}] online: RFID reader + pressure plate + hatch ({len(doors)} doors)")

pending_robot = None
dispensing = False
pressed_since = None
plate_ok = False
last_lamp = (None, None)

while robot.step(TIME_STEP) != -1:
    now = robot.getTime()

    # ---- pressure plate (debounced) --------------------------------------
    if plate.getValue() > 0:
        if pressed_since is None:
            pressed_since = now
        plate_ok = (now - pressed_since) >= PLATE_DEBOUNCE_S
    else:
        pressed_since = None
        plate_ok = False
        if pending_robot and not dispensing:
            print(f"[shelf {shelf_id}] plate released - session with {pending_robot} cancelled")
            pending_robot = None

    # ---- hatch motion ---------------------------------------------------------
    if hatch_close_at is not None and now >= hatch_close_at:
        hatch_target, hatch_close_at, dispensing = 0.0, None, False
        pending_robot = None if not plate_ok else pending_robot
    step = HATCH_SPEED * TIME_STEP / 1000.0
    if hatch_open < hatch_target:
        hatch_open = min(hatch_target, hatch_open + step)
    elif hatch_open > hatch_target:
        hatch_open = max(hatch_target, hatch_open - step)
    for d, field in doors.items():
        sign = -1.0 if d == "HATCH_L" else 1.0
        field.setSFVec3f([HATCH_X[d] + sign * hatch_open, 0.05, 0.98])

    # ---- lamps ------------------------------------------------------------------
    if dispensing:
        s = AMBER
    elif hatch_open > 0.01:
        s = BLUE
    elif plate_ok:
        s = GREEN
    else:
        s = RED
    p = GREEN if plate_ok else RED
    if (s, p) != last_lamp:
        status_lamp.set(s)
        plate_lamp.set(p)
        last_lamp = (s, p)

    # ---- RFID / handshake ------------------------------------------------------
    while reader.getQueueLength() > 0:
        try:
            raw = reader.getString()
        except Exception:
            raw = reader.getData().decode("utf-8")
        reader.nextPacket()
        try:
            msg = json.loads(raw)
        except Exception:
            continue
        mtype, rid = msg.get("type"), msg.get("robot")
        if msg.get("shelf") not in (None, shelf_id) or not rid:
            continue

        if mtype == "RFID_TAG":
            if dispensing:
                continue
            if not plate_ok:
                send_json(reply, {"type": "RFID_NACK", "robot": rid, "shelf": shelf_id, "reason": "NO_LOAD_ON_PLATE"})
                continue
            if pending_robot != rid:
                print(f"[shelf {shelf_id}] RFID read: {rid} - pressure plate engaged")
            pending_robot = rid
            send_json(reply, {"type": "RFID_ACK", "robot": rid, "shelf": shelf_id, "status": "DETECTED"})

        elif mtype == "PICKUP_CONFIRM":
            if rid == pending_robot and plate_ok and not dispensing:
                print(f"[shelf {shelf_id}] handshake complete with {rid}, plate engaged - opening hatch")
                dispensing = True
                hatch_target = HATCH_TRAVEL
                hatch_close_at = now + HATCH_OPEN_FOR_S
                send_json(fleet, {"type": "DISPENSE_REQUEST", "robot": rid, "shelf": shelf_id})
            elif not plate_ok:
                print(f"[shelf {shelf_id}] PICKUP_CONFIRM refused: nothing on the pressure plate")
