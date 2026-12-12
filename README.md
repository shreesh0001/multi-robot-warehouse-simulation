# Drive-in vending machines (cave bay + pressure plate)

Open `worlds/warehouse_rfid.wbt` (Webots R2025a). Press A-H in the 3D view to order.

## Multi-robot operation (3 robots)
Orders: click the 3D view and press A-H (or put letters in controllers/fleet_manager/orders.txt, see
orders.txt.example). They go into ONE queue in the fleet manager; each order is given to the NEAREST idle
robot. Robots no longer read the keyboard.
- Machine reservations: one robot per machine at a time, and only when its product is restocked. A second
  order for the same machine waits in the queue. The reservation is released when the robot has backed out.
- Packing station = one slot. First come, first served; waiting robots queue at numbered spots
  (3.0, 0.0) (3.0, 1.0) (3.0,-1.0) and are sent in only after the previous robot has driven away.
- Traffic: the fleet manager broadcasts every robot's position (an overhead-tracking stand-in; the robots
  still localise themselves with camera + IMU). Robots plan around each other (other robots are temporary
  obstacles), stop for a robot in front, and after a patience limit (robot0 7 s, robot1 5 s, robot2 3 s)
  back off and replan.
- Parking: idle robots return to their own spot: robot0 (-4.5, 0), robot1 (-5.2, 0.9), robot2 (-5.2, -0.9).
- All three robots carry the same sensors/radios. (Before, robots 1 and 2 had no controller, lacked the RFID
  devices and sat in unreachable corners behind machines A and D.)
- Messages: every robot message carries the robot name; each robot reads the fleet radio in ONE place
  (task_manager._pump) so nothing is swallowed.
Test: orders "A H D A F" queued at once. A->robot1, H->robot0, D->robot2 in parallel; the second A waited
until A was restocked and went to the next free robot; packing queue worked; all 5 completed, no failures,
no jumps; closest two robots got: 0.64 m; every robot parked itself afterwards.
Not covered: more than 3 robots, runs longer than ~5 orders, robots 1/2 failing mid-order.

## Machine (protos/VendingMachine.proto)
Arched cave mouth, stone-lined bay, hazard-framed steel pressure plate (TouchSensor), overhead
hatch with sliding doors, glass display window with products, keypad/screen, status lamps,
colour-coded ID pilasters (read by the robot camera).

Lamp: red = idle, green = robot on plate, amber = dispensing, blue = hatch open.
Plate lamp (back wall): red = empty, green = load detected.

## Order cycle
1. A* to the staging spot 0.9 m in front of the machine, creep onto it precisely, face the machine.
2. SELF-LOCALISATION ON THE FACADE: the robot finds the vertical edges of the machine's two
   colour-coded pilasters in the image (4 known edges per machine), matches them to the map and
   triangulates its true position using its IMU heading. If it is off the staging spot it moves there and
   re-checks until within 7 cm; if it cannot see enough it looks left/right, then backs up for a wider view
   and retries. This replaces the old blind 'snap to the nominal position', which let drift build up
   across orders (the cause of the robot stopping 0.5 m off a machine).
3. CAMERA DOCKING: a white beacon on the cave's back wall (known width 0.30 m) is the guide.
   From its position in the image the robot gets its bearing; from its apparent width, its range
   (pinhole model, 1.4 rad FOV). Together with the IMU heading that gives the robot's sideways
   offset from the cave centre line, which it steers to zero while creeping in. It stops when the
   range says it is centred on the pressure plate, and it replaces its odometry pose with the
   camera's (visual localisation), so drift cannot build up. Reversing out is camera-guided too.
4. RFID tag -> the machine ACKs ONLY if the plate feels a load (else RFID_NACK).
5. PICKUP_CONFIRM -> hatch opens -> box free-falls onto the robot -> hatch closes.
6. Robot reverses out, delivers to packing, machine restocks.

## Fixes made after the first field test
- Delivery: the box used to be teleported onto the robot's own spot at the packing station; the physics
  engine shoved the robot sideways (the "sudden jump to the right"). It is now set down on the packing
  mat beside the robot.
- Machines B and C were misread: lit pilasters rendered dull and the renderer's gamma curve turns orange into
  something nearer yellow. Pilasters are now purely self-lit and the colour matcher compares against the
  gamma-corrected colours the camera actually reports and ignores brightness.
- Recovery when the facade is not visible: look further to each side (+-52 deg), back up twice,
  then re-plan a fresh route to the machine, instead of backing up six times in a row.

## Fixes to the previous project
- Shelf RFID devices were never created (`extensionSlot` is not a Robot field) -> now real `children`.
- World was one folder too deep, so shelf_controller was not found -> standard worlds/controllers/protos layout.
- Receiver.getData() returns str in R2025a -> getString().
- Undefined RFID_TAG_REPEAT_S (task_manager) and missing `import math` (fleet_manager).
- Product boxes have mass 0 (static): the fall is animated by fleet_manager, not by physics.
- Robot now creeps to the exact staging spot (old 0.18 m tolerance left it 27 cm off-centre).

## Camera mount (important)
In your world the Camera looked out the robot's RIGHT side with a 90-degree roll, and the Camera
node's own `rotation` field had no effect. The camera is now wrapped in a `Pose` carrying the
correct rotation, so it looks forward and the image is upright. Do not change that rotation
unless you re-check the camera view.

## Tests run (Webots R2025a, headless)
Self-localisation test: odometry started 0.64 m wrong, then orders D, H, B back to back.
D: first visual fix showed the robot 68 cm from its staging spot (the same situation as the stuck
screenshot); it corrected itself (26 cm, then 5 cm) and docked at 0.1 cm. H and B: 25 cm and 9 cm
initial errors corrected to 4 cm / 3 cm before docking, docked at 0.2 / 0.1 cm. All delivered.

Final verification (all with odometry started 0.3 m / 0.2 m wrong): B, C, G, E, D each localised
on their facade (initial errors 35-63 cm corrected to 5-7 cm), docked within 0.3 cm, and delivered;
no position jumps in 311 ground-truth samples across the deliveries. Orders A, H, F also
completed on the previous colour matcher.

Earlier tests:
Drift test: odometry deliberately started 25 cm / 20 cm wrong. Order A (top row): docked from
27 cm sideways error to 1.3 cm, delivered. Orders E (bottom row, error in the other direction)
then D: docked to 0.8 cm / 0.1 cm, delivered; second order started 0.5 cm off centre.
Only robot0 was exercised; robot1/robot2 share the same code and camera mount.

## Tuning
Docking: task_manager.py (DOCK_K, DOCK_STOP_Z, BAY_SPEED), vision.py (locate_beacon). Geometry: warehouse_map.py (SHELF_*, APPROACH_OFFSET, BAY_TARGET_OFFSET). Speeds: task_manager.py (BAY_SPEED).
Hatch timing: shelf_controller.py / fleet_manager.py (HATCH_OPEN_FOR_S, DISPENSE_DELAY_S).
