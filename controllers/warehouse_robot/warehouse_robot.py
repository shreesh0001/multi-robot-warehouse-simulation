"""
warehouse_robot.py
-------------------
Main controller entry point for the single warehouse robot (robot0).

Wires together:
  localization.py  - odometry (wheel encoders) + IMU heading, NO GPS
  vision.py         - camera-based shelf marker identification
  planner.py         - A* over the static occupancy grid (warehouse_map.py)
  task_manager.py    - keyboard order input + full order orchestration

GPS is read here ONLY to print a ground-truth comparison next to the
odometry estimate, for debugging. It is never passed into Localization
and never used to steer the robot - see the "ground truth vs. what the
robot can actually use" separation described in the project brief.
"""

from controller import Robot

from localization import Localization
from task_manager import TaskManager
from warehouse_map import (
    park_spot, GRID_SIZE, GRID_WIDTH, GRID_HEIGHT, X_MIN, X_MAX, Y_MIN, Y_MAX,
)

robot = Robot()
timestep = int(robot.getBasicTimeStep())
name = robot.getName()

print("========================================")
print(" WAREHOUSE AUTONOMOUS ROBOT -", name)
print("========================================")

# -- motors -------------------------------------------------------------
left_motors = [robot.getDevice("front left wheel"), robot.getDevice("back left wheel")]
right_motors = [robot.getDevice("front right wheel"), robot.getDevice("back right wheel")]
for m in left_motors + right_motors:
    m.setPosition(float("inf"))
    m.setVelocity(0.0)

# -- camera (shelf identification) ---------------------------------------
camera = robot.getDevice("camera")
camera.enable(timestep)

# -- long-range communication with fleet_manager -------------------------
emitter = robot.getDevice("emitter")
receiver = robot.getDevice("receiver")
receiver.enable(timestep)

# -- short-range RFID tag + shelf handshake -------------------------------
# The tag emitter has a finite 1.2 m range, so a shelf only sees this robot
# when it is physically inside the shelf's RFID read zone.
rfid_tag = robot.getDevice("rfid_tag")
shelf_handshake = robot.getDevice("shelf_handshake")
shelf_handshake.enable(timestep)

# -- GPS: debug ground-truth ONLY, never used for control -----------------
gps = robot.getDevice("gps")
gps.enable(timestep)

# -- localization (odometry + IMU, no GPS) ---------------------------------
loc = Localization(robot, timestep, start_x=park_spot(name)[0], start_y=park_spot(name)[1])

task_mgr = TaskManager(robot, timestep, loc, left_motors, right_motors,
                        camera, emitter, receiver, rfid_tag, shelf_handshake)

print("Motors, camera and comms initialized.")
print("Occupancy grid: %d x %d cells, cell size=%.2f m, covering x=[%.1f, %.1f] y=[%.1f, %.1f]"
      % (GRID_WIDTH, GRID_HEIGHT, GRID_SIZE, X_MIN, X_MAX, Y_MIN, Y_MAX))
print("(this exact grid is drawn on the floor as GRID_OVERLAY in the Scene Tree)")
print("Robot ready - waiting for orders from the fleet manager.")

DEBUG_EVERY_S = 5.0
last_debug = 0.0
task_mgr.announce_ready()

while task_mgr.step():
    loc.update()

    now = robot.getTime()
    if now - last_debug > DEBUG_EVERY_S:
        last_debug = now
        gx, gy, _ = gps.getValues()
        ex, ey = loc.position()
        drift = ((ex - gx) ** 2 + (ey - gy) ** 2) ** 0.5
        print("[debug] %s odometry=(%.2f, %.2f)  gps ground-truth=(%.2f, %.2f)  drift=%.2f m"
              % (name, ex, ey, gx, gy, drift))

    cmd = task_mgr.poll_command()
    if cmd is None:
        continue
    kind, arg = cmd
    if kind == "ORDER":
        ok = task_mgr.run_order(arg)
        task_mgr.report_done(arg, ok)
        print("[%s] order %s %s - waiting for the next command" % (name, arg, "done" if ok else "FAILED"))
    elif kind == "PARK":
        task_mgr.park(arg)
