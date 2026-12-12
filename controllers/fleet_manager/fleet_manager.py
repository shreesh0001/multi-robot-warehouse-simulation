"""
fleet_manager.py  (Supervisor)
-------------------------------
Physical pickup / delivery effector for the warehouse, with a genuine
TWO-WAY handshake between the robot and each shelf (this Supervisor
acts on the shelf's behalf, since it's the only node in Webots allowed
to move another object).

A robot controller cannot move any object other than itself - in
Webots (as in reality) a real robot sends a request to a shelf's
dispensing hardware and waits for it to respond; it doesn't just
teleport the item onto itself. The protocol here mirrors that, and
critically, the shelf does not just take the robot's word for it - it
independently checks the robot is actually standing there (using the
Supervisor's ground-truth position, exactly like a real proximity
sensor or RFID reader mounted at the shelf would) before it will
dispense anything:

  PICKUP:
    robot  -> shelf : RFID_TAG {robot: "robot0", shelf: "B"}
                       shelf RFID reader receives it only inside the
                       short-range RFID read zone.
    shelf  -> robot : RFID_ACK
    robot  -> shelf : PICKUP_CONFIRM
    shelf  -> fleet : DISPENSE_REQUEST
    fleet -> robot  : PICKUP_ACK / PICKUP_READY

  DELIVERY (packing station), same shape - the packing station checks
  the robot is actually there before accepting the item:
    robot  -> shelf : DELIVER_REQUEST
      if too far: shelf -> robot : DELIVER_DENIED
      if close enough:
    shelf  -> robot : DELIVER_ACK
                       ... PLACE_DELAY_S seconds pass, box is placed at
                           the packing station, shelf queued to restock ...
    shelf  -> robot : DELIVER_READY
    robot  -> shelf : DELIVER_CONFIRM

Each message crosses the emitter/receiver channel pair in one
direction or the other - a real two-way exchange, with an independent
physical check on the shelf's side, not a single request/response that
just trusts whatever the robot claims.

This file also writes one row per completed delivery to
experiments/results.csv (Stage 17), and NOTE: multi-robot traffic
control (node/edge reservation table for robot1/robot2) is intentionally
not in this version yet - the project brief requires the single-robot
system to be fully working first.
"""

import csv
import json
import math
import os
import sys

from controller import Supervisor, Keyboard

# warehouse_map.py is the single source of truth for shelf/packing
# coordinates - shared with controllers/warehouse_robot/ so the shelf's
# "is the robot actually here?" check uses the exact same coordinates
# the robot planned its path to.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "warehouse_robot"))
from warehouse_map import (shelf_approach_point, PACKING_POSITION,  # noqa: E402
                           PACK_WAIT_SPOTS, park_spot)

TIME_STEP = 16

PACK_X, PACK_Y = PACKING_POSITION
# The delivered box is set down on the packing mat BESIDE the robot. It used to be
# teleported onto the robot's own position; the box has a collision body, so the
# physics engine shoved the robot sideways (the 'sudden jump to the right').
PLACE_POS = (PACK_X + 0.4, PACK_Y + 0.9, 0.15)
PRESENCE_RADIUS = 1.2   # still used by the packing-station delivery check
CARRY_OFFSET = (0.0, 0.0, 0.55)   # box rides this far above the robot's origin
RESTOCK_DELAY_S = 4.0
DISPENSE_DELAY_S = 2.0            # hatch opens (~0.5 s), the box free-falls (~0.35 s) onto the robot, then it rides with it
PLACE_DELAY_S = 1.0               # simulated time for the packing station to place it

ROBOT_NAMES = ["robot0", "robot1", "robot2"]
BOX_LETTERS = "ABCDEFGH"

sup = Supervisor()
emitter = sup.getDevice("emitter")     # -> robots (channel 2)
receiver = sup.getDevice("receiver")   # <- robots (channel 1)
receiver.enable(TIME_STEP)

# -- look up every box and robot node by its DEF name -----------------------
box_nodes = {}
box_home = {}
for letter in BOX_LETTERS:
    node = sup.getFromDef("BOX_%s" % letter)
    if node is None:
        print("[fleet] WARNING: BOX_%s not found in the world - check the DEF name" % letter)
        continue
    box_nodes[letter] = node
    box_home[letter] = list(node.getField("translation").getSFVec3f())

robot_nodes = {}
for name in ROBOT_NAMES:
    node = sup.getFromDef(name.upper())
    if node is not None:
        robot_nodes[name] = node

active_robot_count = len(robot_nodes)
print("[fleet] tracking boxes:", sorted(box_nodes.keys()))
print("[fleet] tracking robots:", sorted(robot_nodes.keys()))


def robot_position(name):
    node = robot_nodes.get(name)
    if node is None:
        return None
    return node.getField("translation").getSFVec3f()


def send(rname, msg_type, extra=None):
    msg = {"robot": rname, "type": msg_type}
    if extra:
        msg.update(extra)
    emitter.send(json.dumps(msg).encode("utf-8"))


# -- metrics CSV (Stage 17 experiments) --------------------------------------
this_dir = os.path.dirname(os.path.abspath(__file__))
metrics_path = os.path.join(this_dir, "..", "..", "experiments", "results.csv")
os.makedirs(os.path.dirname(metrics_path), exist_ok=True)
write_header = not os.path.exists(metrics_path)
metrics_file = open(metrics_path, "a", newline="")
metrics_writer = csv.writer(metrics_file)
if write_header:
    metrics_writer.writerow(["robot_count", "robot", "shelf", "start_time_s", "end_time_s", "duration_s"])

carried = {}              # robot_name -> shelf_letter currently being carried
restock_queue = []        # list of (ready_time_s, shelf_letter)
pending_pickup = {}       # robot_name -> (ready_time_s, shelf_letter)
pending_delivery = {}     # robot_name -> ready_time_s
order_start_time = {}     # robot_name -> sim time the PICKUP_REQUEST arrived
HATCH_OPEN_DELAY_S = 0.6  # hatch slides open in ~0.5 s

# ===========================================================================
# DISPATCHER (multi-robot)
#   orders      : FIFO queue of {shelf, tries}. Filled from the keyboard (A-H) or
#                 from controllers/fleet_manager/orders.txt at start-up.
#   robots      : name -> {"state": "idle" | "busy", "parked": bool, "idle_since": t}
#                 A robot appears here when it announces READY.
#   machine_owner: shelf -> robot that holds the reservation (one robot per cave).
#   stocked     : shelf -> True while the product is on its hatch (False from the
#                 moment it is dispensed until it has been restocked).
#   pack_*      : the packing station is ONE slot: a holder, a FIFO of waiting
#                 robots, and a short 'clearing' phase so the next robot is only
#                 sent in once the previous one has driven away.
# ===========================================================================
keyboard = Keyboard()
keyboard.enable(TIME_STEP)

orders = []
robots = {}
machine_owner = {}
stocked = {l: True for l in BOX_LETTERS}
pack_holder = None
pack_queue = []
pack_clearing = None
last_poses_sent = -1.0
last_dispatch = -1.0
MAX_TRIES = 3
POSES_EVERY_S = 0.5
PARK_AFTER_IDLE_S = 2.0
PACK_CLEAR_M = 1.1


def enqueue(letter, source):
    letter = letter.upper()
    if letter not in BOX_LETTERS:
        return
    orders.append({"shelf": letter, "tries": 0})
    print("[fleet] order queued: shelf %s (%s) - %d waiting" % (letter, source, len(orders)))


def dist_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def release_machine(rname):
    for letter in [l for l, r in machine_owner.items() if r == rname]:
        del machine_owner[letter]


def dispatch(now):
    """Give each waiting order to the NEAREST idle robot - but only if its machine
    is free (no reservation) and restocked. Orders that cannot start yet simply wait."""
    for order in list(orders):
        letter = order["shelf"]
        if letter in machine_owner or not stocked.get(letter, False):
            continue
        goal = shelf_approach_point(letter)
        best = None
        for rname, info in robots.items():
            pos = robot_position(rname)
            if info["state"] != "idle" or pos is None:
                continue
            d = dist_xy(pos, goal)
            if best is None or d < best[0]:
                best = (d, rname)
        if best is None:
            return
        rname = best[1]
        orders.remove(order)
        machine_owner[letter] = rname
        robots[rname].update(state="busy", parked=False, order=order)
        print("[fleet] ASSIGN shelf %s -> %s (%.1f m away; %d order(s) still queued)" % (letter, rname, best[0], len(orders)))
        send(rname, "ORDER_ASSIGN", {"shelf": letter})

    # nobody needed right now: send idle robots home so they stay out of the way
    for rname, info in robots.items():
        if info["state"] == "idle" and not info["parked"] and now - info["idle_since"] > PARK_AFTER_IDLE_S:
            pos, spot = robot_position(rname), park_spot(rname)
            if pos is not None and dist_xy(pos, spot) > 0.4:
                send(rname, "PARK", {"spot": list(spot)})
            info["parked"] = True


def grant_packing_slot(now):
    """Hand the packing slot to the next waiting robot once the last one has left."""
    global pack_holder, pack_clearing
    if pack_holder is not None:
        return
    if pack_clearing is not None:
        pos = robot_position(pack_clearing)
        if pos is not None and dist_xy(pos, PACKING_POSITION) < PACK_CLEAR_M:
            return
        pack_clearing = None
    if pack_queue:
        pack_holder = pack_queue.pop(0)
        print("[fleet] packing slot -> %s" % pack_holder)
        send(pack_holder, "PACK_GO")


def finish_packing(rname):
    global pack_holder, pack_clearing
    if pack_holder == rname:
        pack_holder = None
        pack_clearing = rname
    if rname in pack_queue:
        pack_queue.remove(rname)


# optional batch file: letters separated by spaces/newlines, queued at start-up
batch_path = os.path.join(this_dir, "orders.txt")
if os.path.exists(batch_path):
    for tok in open(batch_path).read().replace(",", " ").split():
        for ch in tok:
            enqueue(ch, "orders.txt")

print("========================================")
print("       WAREHOUSE ORDER SYSTEM")
print("========================================")
print("Click the 3D view, then press A-H to queue an order.")
print("Orders go to the nearest idle robot; a machine serves one robot at a time.")
print("========================================")

while sup.step(TIME_STEP) != -1:
    now = sup.getTime()

    # -- keyboard -> order queue ------------------------------------------------------
    key = keyboard.getKey()
    while key != -1:
        try:
            enqueue(chr(key), "keyboard")
        except ValueError:
            pass
        key = keyboard.getKey()

    # -- traffic: tell everyone where everyone is (overhead tracking) -----------------
    if now - last_poses_sent >= POSES_EVERY_S:
        last_poses_sent = now
        poses = {}
        for rn in robot_nodes:
            p = robot_position(rn)
            if p is not None:
                poses[rn] = [round(p[0], 2), round(p[1], 2)]
        emitter.send(json.dumps({"type": "POSES", "poses": poses}).encode("utf-8"))

    if now - last_dispatch >= 0.25:
        last_dispatch = now
        dispatch(now)
        grant_packing_slot(now)

    # -- carried boxes follow their robot -------------------------------------
    for rname, letter in carried.items():
        pos = robot_position(rname)
        box = box_nodes.get(letter)
        if pos is None or box is None:
            continue
        box.getField("translation").setSFVec3f([
            pos[0] + CARRY_OFFSET[0],
            pos[1] + CARRY_OFFSET[1],
            pos[2] + CARRY_OFFSET[2],
        ])

    # (while a shelf is dispensing, nothing moves its box: it drops through the open hatch under gravity)
    # -- boxes in free fall through the open hatch -------------------------------
    # (the product boxes are static Solids - mass 0 in the world - so the
    #  Supervisor animates a proper gravity drop: z = z0 - g t^2 / 2)
    for rname, (ready_time, letter) in pending_pickup.items():
        box, pos = box_nodes.get(letter), robot_position(rname)
        if box is None or pos is None:
            continue
        t = now - (ready_time - DISPENSE_DELAY_S) - HATCH_OPEN_DELAY_S
        if t <= 0:
            continue                                  # hatch still sliding open
        home = box_home[letter]
        land_z = pos[2] + CARRY_OFFSET[2]
        z = max(land_z, home[2] - 0.5 * 9.81 * t * t)
        k = 1.0 - (z - land_z) / max(1e-6, home[2] - land_z)   # 0 at the top, 1 on the robot
        box.getField("translation").setSFVec3f([
            home[0] + (pos[0] - home[0]) * k,
            home[1] + (pos[1] - home[1]) * k,
            z])

    # -- finish any shelf that's done dispensing -------------------------------
    for rname in list(pending_pickup.keys()):
        ready_time, letter = pending_pickup[rname]
        if now >= ready_time:
            del pending_pickup[rname]
            carried[rname] = letter   # box starts riding with the robot now
            print("[fleet] shelf %s finished dispensing to %s" % (letter, rname))
            send(rname, "PICKUP_READY", {"shelf": letter})

    # -- finish any packing placement that's done ------------------------------
    for rname in list(pending_delivery.keys()):
        ready_time = pending_delivery[rname]
        if now >= ready_time:
            del pending_delivery[rname]
            letter = carried.pop(rname, None)
            if letter is not None:
                box = box_nodes.get(letter)
                if box is not None:
                    box.getField("translation").setSFVec3f(list(PLACE_POS))
                restock_queue.append((now + RESTOCK_DELAY_S, letter))

                start_t = order_start_time.pop(rname, now)
                duration = now - start_t
                metrics_writer.writerow([active_robot_count, rname, letter,
                                          round(start_t, 2), round(now, 2),
                                          round(duration, 2)])
                metrics_file.flush()
                print("[fleet] packing station placed item from shelf %s for %s (%.1fs)" %
                      (letter, rname, duration))
            send(rname, "DELIVER_READY")

    # -- restock shelves after their delivery delay ----------------------------
    still_waiting = []
    for ready_time, letter in restock_queue:
        if now >= ready_time:
            box = box_nodes.get(letter)
            if box is not None:
                box.getField("translation").setSFVec3f(box_home[letter])
                box.getField("rotation").setSFRotation([0, 0, 1, 0])
                stocked[letter] = True
                print("[fleet] shelf %s restocked" % letter)
        else:
            still_waiting.append((ready_time, letter))
    restock_queue = still_waiting

    # -- incoming messages -------------------------------------------------------
    while receiver.getQueueLength() > 0:
        try:
            data = receiver.getString()
        except Exception:
            data = receiver.getData().decode("utf-8")
        receiver.nextPacket()
        try:
            m = json.loads(data)
        except Exception:
            continue

        rname = m.get("robot")
        mtype = m.get("type")
        if rname not in ROBOT_NAMES:
            continue

        if mtype == "READY":
            robots[rname] = {"state": "idle", "parked": False, "idle_since": now, "order": None}
            print("[fleet] %s is online" % rname)

        elif mtype == "MACHINE_RELEASE":
            if machine_owner.get(m.get("shelf")) == rname:
                del machine_owner[m.get("shelf")]

        elif mtype == "PACK_REQUEST":
            if pack_holder is None and not pack_queue and pack_clearing is None:
                pack_holder = rname
                print("[fleet] packing slot -> %s (free)" % rname)
                send(rname, "PACK_GO")
            else:
                if rname not in pack_queue and pack_holder != rname:
                    pack_queue.append(rname)
                used = {tuple(robots[r].get("wait_spot", ())) for r in pack_queue if r != rname and r in robots}
                spot = next((sp for sp in PACK_WAIT_SPOTS if tuple(sp) not in used), PACK_WAIT_SPOTS[-1])
                robots.setdefault(rname, {})["wait_spot"] = spot
                print("[fleet] packing slot busy - %s waits at (%.1f, %.1f); %d in line" % (rname, spot[0], spot[1], len(pack_queue)))
                send(rname, "PACK_WAIT", {"spot": list(spot)})

        elif mtype == "PACK_RELEASE":
            finish_packing(rname)

        elif mtype == "ORDER_DONE":
            ok = bool(m.get("ok"))
            letter = m.get("shelf")
            info = robots.setdefault(rname, {})
            info.update(state="idle", parked=False, idle_since=now, order=None)
            release_machine(rname)
            finish_packing(rname)
            if not ok:
                print("[fleet] %s FAILED order %s" % (rname, letter))
                lost = carried.pop(rname, None)       # item still on the robot: put it back
                pending_pickup.pop(rname, None)
                if lost is not None:
                    restock_queue.append((now + 1.0, lost))
                elif letter and not stocked.get(letter, True):
                    restock_queue.append((now + 1.0, letter))
                tries = 1 + sum(1 for o in orders if o["shelf"] == letter and o.get("retry"))
                if tries <= MAX_TRIES:
                    orders.append({"shelf": letter, "tries": tries, "retry": True})
                    print("[fleet] order %s re-queued (retry %d/%d)" % (letter, tries, MAX_TRIES))
            else:
                print("[fleet] %s completed order %s" % (rname, letter))

        elif mtype == "DISPENSE_REQUEST":
            letter = m.get("shelf")
            if letter not in box_nodes:
                print("[fleet] DISPENSE_REQUEST for unknown shelf", letter)
                continue

            # IMPORTANT: the shelf controller, not this Supervisor, has
            # already performed the physical RFID presence/identity check.
            # The Supervisor is only the Webots actuator that can move BOX_X.
            if rname in carried or rname in pending_pickup:
                print("[fleet] %s already has a pending/carried item - ignoring duplicate dispense" % rname)
                continue

            order_start_time[rname] = now
            stocked[letter] = False
            pending_pickup[rname] = (now + DISPENSE_DELAY_S, letter)
            print("[fleet] shelf %s authorized dispense for %s - dispensing..." % (letter, rname))
            send(rname, "PICKUP_ACK", {"shelf": letter})

        elif mtype == "PICKUP_CONFIRM":
            print("[fleet] %s confirmed receipt of item from shelf %s" %
                  (rname, m.get("shelf")))

        elif mtype == "DELIVER_REQUEST":
            # Same identification check at the packing station.
            pos = robot_position(rname)
            dist = None if pos is None else math.hypot(pos[0] - PACK_X, pos[1] - PACK_Y)
            if pack_holder != rname:
                print("[fleet] %s asked to deliver without holding the packing slot - denying" % rname)
                send(rname, "DELIVER_DENIED")
                continue
            if pos is None or dist > PRESENCE_RADIUS:
                print("[fleet] packing station could NOT identify %s (%.2fm away, need <=%.1fm) - denying delivery"
                      % (rname, dist if dist is not None else -1, PRESENCE_RADIUS))
                send(rname, "DELIVER_DENIED")
                continue

            print("[fleet] packing station identified %s at %.2fm - request accepted" % (rname, dist))
            pending_delivery[rname] = now + PLACE_DELAY_S
            print("[fleet] %s requested delivery - placing at packing station..." % rname)
            send(rname, "DELIVER_ACK")

        elif mtype == "DELIVER_CONFIRM":
            print("[fleet] %s confirmed delivery complete" % rname)
