"""
task_manager.py
----------------
Single-robot task orchestration. Ties localization, vision and the
planner together into one order cycle:

  TASK RECEIVED -> IDENTIFY TARGET SHELF -> PLAN PATH (A*) -> NAVIGATE ->
  VISUALLY CONFIRM SHELF -> PICKUP -> CARRY -> NAVIGATE TO PACKING ->
  DELIVER -> TASK COMPLETE

Task input is the keyboard (press A-H in the Webots 3D view) - this is
the "user specifies which shelf to service" mechanism from the spec.
It is unrelated to shelf *identification*, which is done with the
camera in confirm_shelf() below.

Pickup/delivery is not simulated with a print statement: this module
sends a request to fleet_manager.py (a Supervisor), which is the only
node allowed to physically move another object in Webots. That
Supervisor visually attaches the shelf's box to the robot and later
moves it to the packing station - see fleet_manager.py.
"""

import json
import itertools
import math

from controller import Keyboard

from warehouse_map import (shelf_approach_point, PACKING_POSITION,
                           bay_target, bay_heading, beacon_world, BEACON_WIDTH,
                           facade_landmarks, park_spot, PACK_WAIT_SPOTS)
from planner import plan_path
from vision import (
    detect_shelf_marker, scan_votes, DETECTION_PIXEL_FRACTION,
    detect_packing_marker, scan_pack_votes, PACK_DETECTION_FRACTION,
    locate_beacon, find_color_blobs,
)

FORWARD_SPEED = 0.25
TURN_GAIN = 2.0
WAYPOINT_TOLERANCE = 0.18
MAX_WHEEL_VELOCITY = 5.0
WHEEL_RADIUS = 0.11

SEARCH_SWEEP_RAD = 0.35     # ~20 deg: how far to rotate each way while hunting
SWEEP_TIMEOUT_S = 4.0       # max time to reach one sweep extreme
BACKUP_DISTANCE = 0.35      # meters - back away to widen the camera's lateral coverage
CREEP_DISTANCE = 0.55       # meters - then creep back in past the original stop point
MOVE_SPEED = 0.12           # m/s - slow, controlled speed used only while searching
RFID_TAG_REPEAT_S = 0.5     # re-send the RFID tag this often while waiting for an ACK
BAY_SPEED = 0.18            # m/s inside the cave (slow and careful)
CAM_FWD = 0.25              # camera sits this far ahead of the robot origin (world file)
TAN_HALF_FOV = math.tan(0.7)  # camera fieldOfView 1.4 rad
DOCK_STOP_Z = 0.28          # m: camera-to-beacon depth when the robot is centred on the plate
DOCK_K = 2.0                # rad of heading per metre of lateral error
DOCK_MAX_TURN_IN = 0.35     # rad: max heading offset used to correct lateral error
DOCK_LOST_S = 1.5           # abort if the beacon is invisible this long
BAY_TOLERANCE = 0.05        # m: how close to the plate centre counts as 'arrived'
COMMS_TIMEOUT_S = 10.0      # how long to wait for fleet_manager to answer
# -- multi-robot traffic -----------------------------------------------------
POSE_MAX_AGE_S = 3.0        # ignore other-robot positions older than this
BLOCK_NEAR_M = 0.5          # another robot this close (any direction) stops us
BLOCK_AHEAD_M = 0.8         # ...or this close AND roughly in front of us
BLOCK_AHEAD_RAD = 0.7       # 'in front' = within +-40 degrees of our travel direction


def normalize_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class TaskManager:
    def __init__(self, robot, timestep, loc, left_motors, right_motors,
                 camera, emitter, receiver, rfid_tag, shelf_handshake):
        self.robot = robot
        self.timestep = timestep
        self.loc = loc
        self.left_motors = left_motors
        self.right_motors = right_motors
        self.camera = camera
        self.emitter = emitter
        self.receiver = receiver
        self.rfid_tag = rfid_tag
        self.shelf_handshake = shelf_handshake
        self.name = robot.getName()

        # -- fleet messaging / traffic state ------------------------------------
        self.inbox = []            # messages addressed to this robot, in arrival order
        self.poses = {}            # other robots: name -> (x, y, time_received)
        self.avoid = False         # True while travelling: stop for robots in the way
        self.interruptible = False # True while parking: a new order aborts the trip
        self.nav_blocker = None    # name of the robot that made the last navigation fail
        self.blocked_since = None
        try:
            self.index = int(self.name.replace("robot", ""))
        except ValueError:
            self.index = 0

    # -- low-level motion ---------------------------------------------------
    def set_wheel_speed(self, left, right):
        left = max(-MAX_WHEEL_VELOCITY, min(MAX_WHEEL_VELOCITY, left))
        right = max(-MAX_WHEEL_VELOCITY, min(MAX_WHEEL_VELOCITY, right))
        for m in self.left_motors:
            m.setVelocity(left)
        for m in self.right_motors:
            m.setVelocity(right)

    def stop(self):
        self.set_wheel_speed(0.0, 0.0)

    def step(self):
        ok = self.robot.step(self.timestep) != -1
        if ok:
            self._pump()
        return ok

    # -- radio: ONE place reads the fleet channel, so no message is ever swallowed --
    def _pump(self):
        while self.receiver.getQueueLength() > 0:
            try:
                data = self.receiver.getString()
            except Exception:
                data = self.receiver.getData().decode("utf-8")
            self.receiver.nextPacket()
            try:
                m = json.loads(data)
            except Exception:
                continue
            if m.get("type") == "POSES":                       # broadcast: everyone's position
                now = self.robot.getTime()
                for name, xy in m.get("poses", {}).items():
                    if name != self.name:
                        self.poses[name] = (xy[0], xy[1], now)
            elif m.get("robot") == self.name:
                self.inbox.append(m)

    def _others(self):
        """Fresh positions of the other robots: list of (name, x, y)."""
        now = self.robot.getTime()
        return [(n, x, y) for n, (x, y, t) in self.poses.items() if now - t <= POSE_MAX_AGE_S]

    def _blocker(self, x, y, desired):
        """Name of a robot we should not drive into right now, else None."""
        for name, ox, oy in self._others():
            d = math.hypot(ox - x, oy - y)
            if d < BLOCK_NEAR_M:
                return name
            if d < BLOCK_AHEAD_M and abs(normalize_angle(math.atan2(oy - y, ox - x) - desired)) < BLOCK_AHEAD_RAD:
                return name
        return None

    def _order_waiting(self):
        return any(m.get("type") in ("ORDER_ASSIGN",) for m in self.inbox)

    def navigate_to(self, target_x, target_y, tol=None, speed=None):
        """Drive toward one waypoint using odometry+IMU heading (never
        GPS). Same proportional heading-control law validated during
        Stage-1 manual testing, just re-pointed at the odometry estimate."""
        while self.step():
            self.loc.update()
            x, y = self.loc.position()
            dx, dy = target_x - x, target_y - y
            distance = math.hypot(dx, dy)
            if distance < (WAYPOINT_TOLERANCE if tol is None else tol):
                self.stop()
                return True

            desired = math.atan2(dy, dx)

            if self.interruptible and self._order_waiting():
                self.stop()
                return False
            if self.avoid:
                blocker = self._blocker(x, y, desired)
                if blocker:
                    # Someone is in the way: stop and give them a chance to clear. The
                    # lower the robot number, the more patient (priority); when patience
                    # runs out we give up this attempt and the caller backs off + replans.
                    now = self.robot.getTime()
                    if self.blocked_since is None:
                        self.blocked_since = now
                        print("  [traffic] %s: %s is in the way - waiting" % (self.name, blocker))
                    self.stop()
                    if now - self.blocked_since > max(2.5, 7.0 - 2.0 * self.index):
                        self.nav_blocker = blocker
                        self.blocked_since = None
                        return False
                    continue
                self.blocked_since = None
            error = normalize_angle(desired - self.loc.heading())
            forward = (FORWARD_SPEED if speed is None else speed) * max(0.0, math.cos(error))
            turn = TURN_GAIN * error
            self.set_wheel_speed(
                (forward - turn) / WHEEL_RADIUS,
                (forward + turn) / WHEEL_RADIUS,
            )
        return False

    def follow_path(self, waypoints):
        for wx, wy in waypoints[1:]:
            if not self.navigate_to(wx, wy):
                return False
        return True

    def _wait_seconds(self, seconds):
        start = self.robot.getTime()
        self.stop()
        while self.robot.getTime() - start < seconds and self.step():
            self.loc.update()

    def go_to(self, goal, tries=6, interruptible=False):
        """Plan a route that treats the other robots as obstacles, drive it, and
        if somebody blocks us: back off, wait a robot-dependent time, replan."""
        self.interruptible = interruptible
        try:
            for attempt in range(1, tries + 1):
                x, y = self.loc.position()
                obstacles = [(ox, oy) for _, ox, oy in self._others()]
                path = plan_path((x, y), goal, obstacles)
                if not path:
                    print("  [traffic] %s: no free route to (%.1f, %.1f) right now - waiting" % (self.name, goal[0], goal[1]))
                    self._wait_seconds(2.0 + self.index)
                    continue
                self.avoid, self.nav_blocker = True, None
                ok = self.follow_path(path)
                self.avoid = False
                if ok:
                    return True
                if interruptible and self._order_waiting():
                    return False
                if self.nav_blocker:
                    print("  [traffic] %s: backing off from %s and replanning (attempt %d)" % (self.name, self.nav_blocker, attempt))
                    self._reverse_distance(0.3)
                    self._wait_seconds(1.0 + 1.2 * self.index)
                else:
                    return False
            return False
        finally:
            self.avoid = False
            self.interruptible = False

    # -- vision ---------------------------------------------------------------
    def _scan_for(self, matches_fn, diag_fn, duration_s):
        """Stay put and look for `duration_s` seconds, printing a
        diagnostic snapshot (via diag_fn) roughly once a second. Returns
        True the instant matches_fn() reports a confident detection."""
        start = self.robot.getTime()
        last_report = 0.0
        while self.robot.getTime() - start < duration_s:
            if not self.step():
                return False
            if matches_fn():
                return True
            now = self.robot.getTime()
            if now - last_report >= 1.0:
                last_report = now
                diag_fn()
        return False

    def _turn_to_heading(self, target_heading, matches_fn, diag_fn, max_time_s):
        """Rotate in place toward target_heading (using IMU, which does
        not drift), scanning every step via matches_fn(). Stops and
        returns True the instant a confident detection occurs;
        otherwise stops once the target heading is reached (or the
        timeout hits) and returns False."""
        start = self.robot.getTime()
        last_report = 0.0
        while self.robot.getTime() - start < max_time_s:
            if not self.step():
                return False
            if matches_fn():
                self.stop()
                return True

            now = self.robot.getTime()
            if now - last_report >= 1.0:
                last_report = now
                diag_fn()

            error = normalize_angle(target_heading - self.loc.heading())
            if abs(error) < 0.02:
                break
            turn = TURN_GAIN * error
            self.set_wheel_speed(-turn / WHEEL_RADIUS, turn / WHEEL_RADIUS)
        self.stop()
        return False

    def _drive_relative(self, distance_m, matches_fn, diag_fn, max_time_s):
        """Drive straight forward (distance_m > 0) or backward
        (distance_m < 0) along the CURRENT heading by up to
        abs(distance_m) meters, scanning continuously the whole way -
        not just at the end. Stops and returns True the instant
        matches_fn() reports a confident detection; otherwise stops
        after covering the distance (or timing out) and returns False.

        Used for active physical search: rotating in place only helps
        if the marker is somewhere in the camera's cone from the
        CURRENT spot - if odometry drift left the robot too far from
        (or too close to) the shelf for that cone to reach the marker
        at all, no amount of turning will find it. Changing standoff
        distance changes how much lateral error the camera's field of
        view can tolerate (farther away = wider forgiving cone), which
        is exactly the failure mode marginal/lost markers showed."""
        sign = 1.0 if distance_m >= 0 else -1.0
        target = abs(distance_m)
        start_x, start_y = self.loc.position()
        start = self.robot.getTime()
        last_report = 0.0

        while self.robot.getTime() - start < max_time_s:
            if not self.step():
                return False
            if matches_fn():
                self.stop()
                return True

            x, y = self.loc.update()
            traveled = math.hypot(x - start_x, y - start_y)
            if traveled >= target:
                break

            now = self.robot.getTime()
            if now - last_report >= 1.0:
                last_report = now
                diag_fn()

            speed = sign * MOVE_SPEED / WHEEL_RADIUS
            self.set_wheel_speed(speed, speed)

        self.stop()
        return False

    def _print_vision_diag(self):
        votes, samples, brightness = scan_votes(self.camera)
        top = sorted(votes.items(), key=lambda kv: -kv[1])[:3]
        top_str = ", ".join("%s=%.1f%%" % (L, 100.0 * c / max(1, samples)) for L, c in top)
        print("  [vision] avg_brightness=%.0f  need>=%.1f%%  top3: %s"
              % (brightness, 100.0 * DETECTION_PIXEL_FRACTION, top_str))

    def _print_pack_diag(self):
        hits, samples, brightness = scan_pack_votes(self.camera)
        pct = 100.0 * hits / max(1, samples)
        print("  [vision:pack] avg_brightness=%.0f  need>=%.1f%%  got=%.1f%%"
              % (brightness, 100.0 * PACK_DETECTION_FRACTION, pct))

    def _look_and_sweep(self, matches_fn, diag_fn, look_s=1.5):
        """One look-then-rotate-sweep pass from wherever the robot
        currently is. Used as a sub-step at each standoff distance in
        _confirm()'s multi-stage search."""
        heading = self.loc.heading()
        if self._scan_for(matches_fn, diag_fn, look_s):
            return True
        if self._turn_to_heading(normalize_angle(heading + SEARCH_SWEEP_RAD),
                                  matches_fn, diag_fn, SWEEP_TIMEOUT_S):
            return True
        if self._turn_to_heading(normalize_angle(heading - SEARCH_SWEEP_RAD),
                                  matches_fn, diag_fn, SWEEP_TIMEOUT_S * 1.5):
            return True
        self._turn_to_heading(heading, matches_fn, diag_fn, 3.0)
        return False

    def _confirm(self, matches_fn, diag_fn, not_found_msg):
        """Multi-stage active search used by both confirm_shelf() and
        confirm_packing(). The robot does NOT just give up after one
        look - it repositions itself and keeps trying:

          1. Look + sweep right where it stopped (cheapest case).
          2. Back away (widens how much lateral drift the camera's
             field of view can tolerate) + look + sweep again.
          3. Creep back in past the original point, closer to the
             shelf (covers the opposite failure mode: having stopped
             too far away) + look + sweep again.
          4. Only after all of that fails does it give up and report
             "could not confirm" - the order then aborts cleanly.

        Odometry keeps tracking position throughout every stage (it's
        continuously integrated regardless of what maneuver is
        running), so nothing here corrupts localization - it's just
        the robot actively using its own mobility to compensate for
        drift, instead of standing still and hoping."""
        if self._look_and_sweep(matches_fn, diag_fn):
            return True

        print(" ", not_found_msg)
        print("  Backing up to widen the field of view, then searching again")
        if self._drive_relative(-BACKUP_DISTANCE, matches_fn, diag_fn, 6.0):
            return True
        if self._look_and_sweep(matches_fn, diag_fn, look_s=1.0):
            return True

        print("  Still not found - creeping back in and searching again")
        if self._drive_relative(CREEP_DISTANCE, matches_fn, diag_fn, 8.0):
            return True
        if self._look_and_sweep(matches_fn, diag_fn, look_s=1.0):
            return True

        return False

    def confirm_shelf(self, expected_letter):
        """Look for `expected_letter`'s marker until confirmed,
        actively repositioning if needed. The robot is stationary here
        at the start - only ever called right after navigate_to
        stops."""
        return self._confirm(
            matches_fn=lambda: detect_shelf_marker(self.camera) == expected_letter,
            diag_fn=self._print_vision_diag,
            not_found_msg="Marker not visible standing still - searching",
        )

    def confirm_packing(self):
        """Same idea as confirm_shelf(), for the packing-station
        landmark. Used to correct pose a second time per round trip -
        see localization.py's correct_with_packing()."""
        return self._confirm(
            matches_fn=lambda: detect_packing_marker(self.camera),
            diag_fn=self._print_pack_diag,
            not_found_msg="Packing marker not visible standing still - searching",
        )

    # -- comms with fleet_manager (pickup/delivery effector) ------------------
    def _send(self, msg):
        self.emitter.send(json.dumps(msg).encode("utf-8"))

    def _wait_for_msg(self, msg_types, timeout_s=COMMS_TIMEOUT_S):
        """Wait for any message of `msg_types` addressed to this robot (read from the
        inbox filled by _pump). Returns the message dict, or None on timeout."""
        start = self.robot.getTime()
        while True:
            for i, m in enumerate(self.inbox):
                if m.get("type") in msg_types:
                    return self.inbox.pop(i)
            if self.robot.getTime() - start >= timeout_s or not self.step():
                return None

    def _wait_for_any(self, msg_types, timeout_s=COMMS_TIMEOUT_S):
        m = self._wait_for_msg(msg_types, timeout_s)
        return m.get("type") if m else None

    def _wait_for(self, msg_type, timeout_s=COMMS_TIMEOUT_S):
        return self._wait_for_any([msg_type], timeout_s) == msg_type

    def _send_rfid_tag(self, shelf_letter):
        self.rfid_tag.send(json.dumps({
            "type": "RFID_TAG",
            "robot": self.name,
            "shelf": shelf_letter,
        }).encode("utf-8"))

    def _wait_for_rfid_ack(self, shelf_letter, timeout_s=COMMS_TIMEOUT_S):
        start = self.robot.getTime()
        last_tag = -1.0
        nacked = False
        while self.robot.getTime() - start < timeout_s:
            if not self.step():
                return False
            now = self.robot.getTime()
            if last_tag < 0 or now - last_tag >= RFID_TAG_REPEAT_S:
                self._send_rfid_tag(shelf_letter)
                last_tag = now
            while self.shelf_handshake.getQueueLength() > 0:
                try:
                    data = self.shelf_handshake.getString()
                except Exception:
                    data = self.shelf_handshake.getData().decode("utf-8")
                self.shelf_handshake.nextPacket()
                try:
                    m = json.loads(data)
                except Exception:
                    continue
                if m.get("type") == "RFID_NACK" and m.get("shelf") == shelf_letter:
                    if not nacked:
                        print("  <- RFID_NACK:", m.get("reason"), "(waiting for the pressure plate)")
                        nacked = True
                    continue
                if (m.get("type") == "RFID_ACK" and
                        m.get("robot") == self.name and
                        m.get("shelf") == shelf_letter):
                    return True
        return False

    # -- cave bay (drive-in vending machine) -----------------------------------
    def _face_heading(self, target, max_time_s=8.0):
        """Rotate in place to a heading (IMU) so the drive-in is straight."""
        start = self.robot.getTime()
        while self.robot.getTime() - start < max_time_s and self.step():
            self.loc.update()
            err = normalize_angle(target - self.loc.heading())
            if abs(err) < 0.03:
                break
            turn = max(-1.2, min(1.2, TURN_GAIN * err))
            self.set_wheel_speed(-turn / WHEEL_RADIUS, turn / WHEEL_RADIUS)
        self.stop()

    # -- visual self-localisation at a machine --------------------------------
    def _facade_edges(self, letter):
        """Vertical pilaster edges visible right now, as camera-relative
        bearings (rad, + = to the left) plus the yaw they were taken at.
        Edges cut off by the image border are discarded."""
        width = self.camera.getWidth()
        yaw = self.loc.heading()
        rel = []
        for x0, x1 in find_color_blobs(self.camera, letter):
            for col in ((x0 if x0 > 0 else None), (x1 + 1 if x1 < width - 1 else None)):
                if col is None:
                    continue
                xn = (col / float(width) - 0.5) * 2.0 * TAN_HALF_FOV
                rel.append(-math.atan(xn))
        return {"yaw": yaw, "rel": sorted(rel, reverse=True)}

    def _solve_facade(self, letter, frames):
        """Triangulate the robot position from pilaster-edge bearings.
        Each observed edge must be matched to one of the 4 known edges. We
        try every order-preserving matching (the prior from odometry is only
        used to order/rank, not trusted) and keep the one that agrees best
        (smallest residual; ties go to the one closest to the prior)."""
        lm = facade_landmarks(letter)
        prior = self.loc.position()
        per_frame = []
        for f in frames:
            if not f["rel"]:
                continue
            cx = prior[0] + CAM_FWD * math.cos(f["yaw"])
            cy = prior[1] + CAM_FWD * math.sin(f["yaw"])
            order = sorted(range(4), key=lambda i: -normalize_angle(
                math.atan2(lm[i][1] - cy, lm[i][0] - cx) - f["yaw"]))
            k = len(f["rel"])
            if k > 4:
                return None
            per_frame.append([(f, [order[j] for j in combo])
                              for combo in itertools.combinations(range(4), k)])
        if not per_frame or sum(len(f["rel"]) for f in frames) < 2:
            return None
        best = None
        for choice in itertools.product(*per_frame):
            lines = []
            for f, idxs in choice:
                for rel, i in zip(f["rel"], idxs):
                    lines.append((f["yaw"] + rel, f["yaw"], lm[i]))
            a00 = a01 = a11 = b0 = b1 = 0.0
            rows = []
            for phi, yaw, e in lines:
                nx, ny = -math.sin(phi), math.cos(phi)
                rhs = nx * e[0] + ny * e[1] - CAM_FWD * (nx * math.cos(yaw) + ny * math.sin(yaw))
                a00 += nx * nx; a01 += nx * ny; a11 += ny * ny
                b0 += nx * rhs; b1 += ny * rhs
                rows.append((nx, ny, rhs))
            det = a00 * a11 - a01 * a01
            if det < 0.03 * len(lines) ** 2 * 0.25:
                continue                                   # bearings nearly parallel
            px = (b0 * a11 - b1 * a01) / det
            py = (a00 * b1 - a01 * b0) / det
            rms = math.sqrt(sum((nx * px + ny * py - r) ** 2 for nx, ny, r in rows) / len(rows))
            dist = math.hypot(px - prior[0], py - prior[1])
            if dist > 1.6:
                continue
            score = rms * 10.0 + dist * 0.2
            if best is None or score < best[0]:
                best = (score, px, py, rms, len(lines))
        if best is None or best[3] > 0.05:
            return None
        return best[1], best[2], best[3], best[4]

    def _settle(self, steps=4):
        for _ in range(steps):
            self.step()
        self.loc.update()

    def _localize_facade(self, letter, wide=False):
        """Look at the machine (and, if needed, a little to each side) and
        return (x, y) of the robot from the pilaster edges, or None."""
        a = bay_heading(letter)
        frames = []
        for off in ((0.0, 0.45, -0.45, 0.9, -0.9) if wide else (0.0, 0.45, -0.45)):
            self._face_heading(a + off)
            self._settle()
            frames.append(self._facade_edges(letter))
            fix = self._solve_facade(letter, frames)
            if fix:
                self._face_heading(a)
                return fix[0], fix[1]
        self._face_heading(a)
        return None

    def _reverse_distance(self, dist, speed=0.2):
        """Back straight up by odometry (used only to widen the camera's view)."""
        x0, y0 = self.loc.position()
        while self.step():
            x, y = self.loc.update()
            if math.hypot(x - x0, y - y0) >= dist:
                break
            self.set_wheel_speed(-speed / WHEEL_RADIUS, -speed / WHEEL_RADIUS)
        self.stop()

    def align_to_machine(self, letter, max_tries=6):
        """Self-correcting arrival: localise from the machine's own facade,
        move to the exact staging spot, check again, until within 7 cm."""
        sx, sy = shelf_approach_point(letter)
        for attempt in range(1, max_tries + 1):
            fix = self._localize_facade(letter, wide=attempt >= 3)
            if fix is None:
                if attempt <= 2:
                    print("  [align %d] cannot see machine %s clearly - backing up for a wider view" % (attempt, letter))
                    self._reverse_distance(0.3)
                else:
                    print("  [align %d] still lost - re-planning a fresh route to machine %s" % (attempt, letter))
                    path = plan_path(self.loc.position(), (sx, sy))
                    if path:
                        self.follow_path(path)
                        self.stop()
                continue
            ox, oy = self.loc.position()
            self.loc.x, self.loc.y = fix
            err = math.hypot(sx - fix[0], sy - fix[1])
            print("  [align %d] visual fix (%.2f, %.2f); odometry was off by %.0f cm; %.0f cm from staging spot"
                  % (attempt, fix[0], fix[1], 100 * math.hypot(ox - fix[0], oy - fix[1]), 100 * err))
            if err < 0.07:
                return True
            self.navigate_to(sx, sy, tol=0.05, speed=0.15)
            self.stop()
        return False

    # -- camera docking ------------------------------------------------------
    def _beacon_fix(self, letter, obs):
        """Turn one beacon observation into a pose fix (pinhole model).
        Returns dict(lat, along, depth, x, y): lat = robot offset from the
        cave centre line (+ = left of travel direction), along = distance from
        the robot origin to the beacon along the cave axis, depth = camera
        depth to the beacon, (x, y) = the robot position implied by the image."""
        a = bay_heading(letter)
        yaw = self.loc.heading()
        xn = (obs["cx"] - 0.5) * 2.0 * TAN_HALF_FOV        # image right = robot right
        depth = BEACON_WIDTH / (2.0 * TAN_HALF_FOV * max(obs["frac"], 1e-3))
        ray = depth * math.sqrt(1.0 + xn * xn)
        phi = yaw - math.atan(xn)                           # world bearing camera -> beacon
        bx, by = beacon_world(letter)
        rx = bx - ray * math.cos(phi) - CAM_FWD * math.cos(yaw)
        ry = by - ray * math.sin(phi) - CAM_FWD * math.sin(yaw)
        ax, ay = math.cos(a), math.sin(a)
        lat = (rx - bx) * (-ay) + (ry - by) * ax
        along = (bx - rx) * ax + (by - ry) * ay
        return {"lat": lat, "along": along, "depth": depth, "x": rx, "y": ry}

    def _apply_fix(self, letter, fix):
        """Visual localization: replace the odometry pose with the camera's.
        Far away (depth > 1.3 m) range from apparent size is coarse, so only the
        lateral part is trusted there; close in, the full fix is."""
        bx, by = beacon_world(letter)
        a = bay_heading(letter)
        ax, ay = math.cos(a), math.sin(a)
        ox, oy = self.loc.position()
        along = fix["along"] if fix["depth"] <= 1.3 else (bx - ox) * ax + (by - oy) * ay
        lat = fix["lat"]
        self.loc.x = bx - along * ax + lat * (-ay)
        self.loc.y = by - along * ay + lat * ax

    def dock_into_bay(self, letter, timeout_s=45.0):
        """Drive into the cave USING THE CAMERA: steer onto the cave's centre
        line from the white beacon's bearing, stop when its apparent size says
        we are centred on the pressure plate. Odometry is corrected as we go."""
        a = bay_heading(letter)
        start = self.robot.getTime()
        obs, frame, lost_since, last_print = None, 0, None, 0.0
        print("  Docking: steering on the beacon (camera)")
        while self.robot.getTime() - start < timeout_s and self.step():
            self.loc.update()
            frame += 1
            if frame % 3 == 1:
                raw = locate_beacon(self.camera)
                obs = self._beacon_fix(letter, raw) if raw else None
                if obs:
                    self._apply_fix(letter, obs)
            now = self.robot.getTime()
            yaw = self.loc.heading()
            if obs is None:
                lost_since = lost_since or now
                if now - lost_since > DOCK_LOST_S:
                    print("  Docking: beacon lost - aborting")
                    self.stop()
                    return False
                desired = a                                  # hold the axis while blind
            else:
                lost_since = None
                if obs["depth"] <= DOCK_STOP_Z:
                    break
                desired = a - max(-DOCK_MAX_TURN_IN, min(DOCK_MAX_TURN_IN, DOCK_K * obs["lat"]))
                if now - last_print > 1.0:
                    last_print = now
                    print("    dock: lateral %+5.1f cm   depth %.2f m" % (obs["lat"] * 100, obs["depth"]))
            err = normalize_angle(desired - yaw)
            turn = max(-1.2, min(1.2, TURN_GAIN * err))
            fwd = BAY_SPEED * max(0.0, math.cos(err)) ** 3 if abs(err) < 0.6 else 0.0
            self.set_wheel_speed((fwd - turn) / WHEEL_RADIUS, (fwd + turn) / WHEEL_RADIUS)
        self.stop()
        if obs is None or obs["depth"] > DOCK_STOP_Z + 0.03:
            print("  Docking: did not reach the plate")
            return False
        print("  Docked: lateral %+.1f cm from the centre line, on the plate" % (obs["lat"] * 100))
        return True

    def exit_bay(self, letter):
        """Reverse out along the centre line (camera keeps us centred) back to
        the staging spot."""
        sx, sy = shelf_approach_point(letter)
        a = bay_heading(letter)
        print("  Reversing out of the cave (camera-guided)")
        frame, obs = 0, None
        start = self.robot.getTime()
        while self.robot.getTime() - start < 30.0 and self.step():
            x, y = self.loc.update()
            frame += 1
            if frame % 3 == 1:
                raw = locate_beacon(self.camera)
                obs = self._beacon_fix(letter, raw) if raw else None
                if obs:
                    self._apply_fix(letter, obs)
                    x, y = self.loc.position()
            if math.hypot(sx - x, sy - y) < BAY_TOLERANCE:
                break
            lat = obs["lat"] if obs else 0.0
            desired = a + max(-DOCK_MAX_TURN_IN, min(DOCK_MAX_TURN_IN, DOCK_K * lat))   # reversing: sign flips
            turn = max(-1.2, min(1.2, TURN_GAIN * normalize_angle(desired - self.loc.heading())))
            self.set_wheel_speed((-BAY_SPEED - turn) / WHEEL_RADIUS, (-BAY_SPEED + turn) / WHEEL_RADIUS)
        self.stop()

    def request_pickup(self, shelf_letter):
        """Shelf-side RFID handshake.

        1) Robot's short-range RFID tag is read by the requested shelf.
        2) Shelf replies with RFID_ACK, proving that the shelf detected this
           robot inside its RFID read zone.
        3) Robot sends PICKUP_CONFIRM on the same short-range link.
        4) Only then does the shelf request physical dispensing from the
           Supervisor actuator.
        """
        self.stop()
        print("  -> RFID_TAG broadcast for shelf", shelf_letter)
        if not self._wait_for_rfid_ack(shelf_letter):
            print("RFID TIMED OUT - shelf did not detect this robot")
            return False
        print("  <- RFID_ACK received from shelf", shelf_letter)

        self.rfid_tag.send(json.dumps({
            "type": "PICKUP_CONFIRM",
            "robot": self.name,
            "shelf": shelf_letter,
        }).encode("utf-8"))
        print("  -> PICKUP_CONFIRM sent to shelf", shelf_letter)
        print("  Shelf handshake complete - waiting for physical dispense")

        if not self._wait_for("PICKUP_READY"):
            print("PICKUP TIMED OUT waiting for READY")
            return False
        print("  <- PICKUP_READY received - item is on the robot")
        print("ITEM PICKED UP!")
        return True

    def request_delivery(self):
        """Same two-way handshake shape as request_pickup(), with the
        packing station instead of a shelf."""
        self.stop()
        print("  -> DELIVER_REQUEST sent")
        self._send({"robot": self.name, "type": "DELIVER_REQUEST"})

        reply = self._wait_for_any(["DELIVER_ACK", "DELIVER_DENIED"])
        if reply is None:
            print("DELIVERY TIMED OUT waiting for a response - is fleet_manager running?")
            return False
        if reply == "DELIVER_DENIED":
            print("  <- DELIVER_DENIED - packing station could not identify this robot as present")
            return False
        print("  <- DELIVER_ACK received - packing station identified the robot, placing item...")

        if not self._wait_for("DELIVER_READY"):
            print("DELIVERY TIMED OUT waiting for READY")
            return False
        print("  <- DELIVER_READY received - item placed")

        self._send({"robot": self.name, "type": "DELIVER_CONFIRM"})
        print("  -> DELIVER_CONFIRM sent")
        print("ITEM DELIVERED!")
        return True

    # -- orders come from the fleet manager's dispatcher ----------------------------
    def announce_ready(self):
        self._send({"robot": self.name, "type": "READY"})

    def poll_command(self):
        """Non-blocking: next command from the fleet manager, or None.
        ("ORDER", letter) or ("PARK", (x, y))."""
        for i, m in enumerate(self.inbox):
            if m.get("type") == "ORDER_ASSIGN":
                self.inbox.pop(i)
                return ("ORDER", m["shelf"])
            if m.get("type") == "PARK":
                self.inbox.pop(i)
                return ("PARK", tuple(m["spot"]))
        return None

    def report_done(self, shelf_letter, ok):
        self.stop()
        self._send({"robot": self.name, "type": "ORDER_DONE", "shelf": shelf_letter, "ok": bool(ok)})

    def park(self, spot):
        print("[%s] returning to parking spot (%.1f, %.1f)" % (self.name, spot[0], spot[1]))
        self.go_to(spot, tries=4, interruptible=True)
        self.stop()

    # -- full order cycle -----------------------------------------------------
    def run_order(self, shelf_letter):
        print()
        print("========================================")
        print("NEW ORDER: shelf", shelf_letter)
        print("========================================")

        approach = shelf_approach_point(shelf_letter)

        # PHASE 1: A* to the shelf
        print("PHASE 1: planning + navigating to shelf", shelf_letter)
        if not self.go_to(approach):
            print("NAVIGATION TO SHELF FAILED")
            self.stop()
            return False

        # PHASE 2: arrive by odometry (approximate), then CORRECT using the
        # machine's own facade as a landmark - this is what stops drift from
        # accumulating across orders.
        print("PHASE 2: localising on machine %s's facade (camera)" % shelf_letter)
        if not self.align_to_machine(shelf_letter):
            print("COULD NOT LOCALISE ON MACHINE", shelf_letter, "- aborting order")
            self.stop()
            return False
        print("Machine", shelf_letter, "visually identified and pose corrected")

        # PHASE 2b: drive into the cave, onto the pressure plate
        print("PHASE 2b: entering the machine's cave bay")
        if not self.dock_into_bay(shelf_letter):
            print("COULD NOT ENTER THE BAY")
            self.exit_bay(shelf_letter)
            self._send({"robot": self.name, "type": "MACHINE_RELEASE", "shelf": shelf_letter})
            return False

        # PHASE 3: RFID handshake + pickup. The machine only answers while
        # the pressure plate feels the robot's weight.
        print("PHASE 3: requesting pickup")
        picked = self.request_pickup(shelf_letter)

        # PHASE 3b: back out of the cave (also after a failed pickup)
        print("PHASE 3b: leaving the bay")
        self.exit_bay(shelf_letter)
        # the cave is free again: the dispatcher may now send another robot to it
        self._send({"robot": self.name, "type": "MACHINE_RELEASE", "shelf": shelf_letter})
        if not picked:
            return False

        # PHASE 4: packing station. It is ONE slot, so ask the fleet manager for it.
        # If it is taken we wait at a numbered waiting spot until told PACK_GO.
        print("PHASE 4: requesting the packing slot")
        self._send({"robot": self.name, "type": "PACK_REQUEST"})
        reply = self._wait_for_msg(("PACK_GO", "PACK_WAIT"), timeout_s=15.0)
        if reply is None:
            print("NO ANSWER FROM FLEET MANAGER ABOUT THE PACKING SLOT")
            return False
        if reply["type"] == "PACK_WAIT":
            spot = tuple(reply["spot"])
            print("  packing slot busy - waiting at spot (%.1f, %.1f)" % spot)
            if not self.go_to(spot, tries=10):
                # Could not reach the numbered spot (traffic). Do NOT abandon the order:
                # the item is on board. Just wait where we are until the slot is ours.
                print("  could not reach the waiting spot - waiting here instead")
            if self._wait_for_msg(("PACK_GO",), timeout_s=300.0) is None:
                print("WAITED TOO LONG FOR THE PACKING SLOT")
                self._send({"robot": self.name, "type": "PACK_RELEASE"})
                return False
        print("  packing slot granted - going in")
        if not self.go_to(PACKING_POSITION):
            print("NAVIGATION TO PACKING FAILED")
            self.stop()
            self._send({"robot": self.name, "type": "PACK_RELEASE"})
            return False

        # PHASE 4b: visually confirm packing station - a second landmark
        # correction so drift doesn't accumulate over the whole round
        # trip before it can be corrected again. Not fatal if it fails:
        # the robot already navigated here via A*, so we still attempt
        # delivery - we just lose this correction opportunity.
        print("PHASE 4b: confirming packing station with camera")
        if self.confirm_packing():
            print("Packing station visually confirmed (no blind pose snap: the machine facade re-localises us)")
        else:
            print("Could not visually confirm packing station - continuing")

        # PHASE 5: deliver (physical box motion via fleet_manager)
        print("PHASE 5: requesting delivery")
        delivered = self.request_delivery()
        self._send({"robot": self.name, "type": "PACK_RELEASE"})   # slot is free for the next robot
        if not delivered:
            return False

        print("========================================")
        print("ORDER COMPLETE - shelf", shelf_letter)
        print("========================================")
        return True
