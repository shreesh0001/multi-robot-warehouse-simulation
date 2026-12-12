"""
warehouse_map.py
-----------------
Static knowledge about the warehouse layout: shelf positions, marker
colors, packing/start locations, and the occupancy grid used by the
A* planner (planner.py).

Every coordinate here matches worlds/warehouse.wbt exactly. If the world
is edited (a shelf moved, a new shelf added), update ONLY this file -
nothing else in the controller should ever hardcode a coordinate.
"""

# ---------------------------------------------------------------------------
# Grid parameters used by planner.py
# ---------------------------------------------------------------------------
X_MIN, X_MAX = -5.5, 5.5
Y_MIN, Y_MAX = -4.0, 4.0
GRID_SIZE = 0.3

GRID_WIDTH = int(round((X_MAX - X_MIN) / GRID_SIZE)) + 1
GRID_HEIGHT = int(round((Y_MAX - Y_MIN) / GRID_SIZE)) + 1

# ---------------------------------------------------------------------------
# Shelf geometry - must match the Box "size"/"translation" of each
# shelf_X Solid in warehouse.wbt.
# ---------------------------------------------------------------------------
SHELF_LENGTH = 1.7    # machine footprint along x  (VendingMachine.proto)
SHELF_WIDTH = 1.4     # machine footprint along y (depth, incl. the cave)
SAFETY_MARGIN = 0.4   # clearance inflated around every shelf for A*

SHELF_X = [-4.5, -1.5, 1.5, 4.5]
TOP_ROW_Y = 2.9        # machines A-D (front face at y = 2.2)
BOTTOM_ROW_Y = -2.9    # machines E-H (front face at y = -2.2)

# letter -> (center_x, center_y, row)
SHELVES = {
    "A": (-4.5, TOP_ROW_Y, "TOP"),
    "B": (-1.5, TOP_ROW_Y, "TOP"),
    "C": (1.5, TOP_ROW_Y, "TOP"),
    "D": (4.5, TOP_ROW_Y, "TOP"),
    "E": (-4.5, BOTTOM_ROW_Y, "BOTTOM"),
    "F": (-1.5, BOTTOM_ROW_Y, "BOTTOM"),
    "G": (1.5, BOTTOM_ROW_Y, "BOTTOM"),
    "H": (4.5, BOTTOM_ROW_Y, "BOTTOM"),
}

# Staging spot: the robot stops 1.6 m from the machine's centre line
# (0.9 m from its front face), in front of the cave mouth, to read the
# colour-coded ID pilasters with its camera. From here it drives straight
# into the cave (see bay_target / bay_heading) and onto the pressure plate.
APPROACH_OFFSET = 1.6
FACE_OFFSET = SHELF_WIDTH / 2.0      # centre -> front face (0.7 m)
BAY_TARGET_OFFSET = 0.05             # pressure-plate centre, measured from the machine centre, toward the back wall

# Approximate normalized RGB of each shelf's marker plate, exactly as
# authored in warehouse.wbt (PBRAppearance baseColor). vision.py matches
# what the camera actually sees against this table - this file is the
# ONLY place the "known" marker colors live, the same way a real system
# would keep a lookup table of AprilTag/QR IDs.
MARKER_COLORS = {
    "A": (1.0, 0.0, 0.0),
    "B": (1.0, 0.5, 0.0),
    "C": (1.0, 1.0, 0.0),
    "D": (0.0, 1.0, 0.0),
    "E": (0.0, 1.0, 1.0),
    "F": (0.0, 0.0, 1.0),
    "G": (0.6, 0.0, 1.0),
    "H": (1.0, 0.0, 1.0),
}

PACKING_POSITION = (4.8, 0.0)
START_POSITION = (-4.5, 0.0)


def shelf_center(letter):
    x, y, _ = SHELVES[letter]
    return (x, y)


def shelf_approach_point(letter):
    """World (x, y) the robot should navigate to and stop at, facing that
    shelf's marker plate."""
    x, y, row = SHELVES[letter]
    if row == "TOP":
        return (x, y - APPROACH_OFFSET)
    return (x, y + APPROACH_OFFSET)


def bay_target(letter):
    """World (x, y) of the pressure-plate centre inside the cave: where
    the robot must stop to be fully on the plate and under the hatch."""
    x, y, row = SHELVES[letter]
    return (x, y + BAY_TARGET_OFFSET) if row == "TOP" else (x, y - BAY_TARGET_OFFSET)


BEACON_LOCAL_Y = 0.585   # white dock beacon on the cave's back wall (VendingMachine.proto)
BEACON_WIDTH = 0.30      # m, known size -> lets the camera compute range


def beacon_world(letter):
    """World (x, y) of the dock beacon (centre of its front face)."""
    x, y, row = SHELVES[letter]
    return (x, y + BEACON_LOCAL_Y) if row == "TOP" else (x, y - BEACON_LOCAL_Y)


def bay_heading(letter):
    """Yaw (rad) the robot must hold to drive straight into the cave."""
    import math
    return math.pi / 2 if SHELVES[letter][2] == "TOP" else -math.pi / 2


def world_to_grid(x, y):
    gx = int(round((x - X_MIN) / GRID_SIZE))
    gy = int(round((y - Y_MIN) / GRID_SIZE))
    gx = max(0, min(GRID_WIDTH - 1, gx))
    gy = max(0, min(GRID_HEIGHT - 1, gy))
    return gx, gy


def grid_to_world(gx, gy):
    return (X_MIN + gx * GRID_SIZE, Y_MIN + gy * GRID_SIZE)


def build_occupancy_grid():
    """Returns a 2D list [gy][gx]; 0 = free, 1 = occupied (inflated shelf
    footprint, includes SAFETY_MARGIN so the planner keeps the robot's
    body clear of every shelf automatically)."""
    grid = [[0] * GRID_WIDTH for _ in range(GRID_HEIGHT)]
    shelf_ys = [TOP_ROW_Y, BOTTOM_ROW_Y]
    for gy in range(GRID_HEIGHT):
        for gx in range(GRID_WIDTH):
            x, y = grid_to_world(gx, gy)
            for sx in SHELF_X:
                for sy in shelf_ys:
                    min_x = sx - SHELF_LENGTH / 2 - SAFETY_MARGIN
                    max_x = sx + SHELF_LENGTH / 2 + SAFETY_MARGIN
                    min_y = sy - SHELF_WIDTH / 2 - SAFETY_MARGIN
                    max_y = sy + SHELF_WIDTH / 2 + SAFETY_MARGIN
                    if min_x <= x <= max_x and min_y <= y <= max_y:
                        grid[gy][gx] = 1
    return grid


# Facade landmarks (VendingMachine.proto): each machine has two ID pilasters,
# 0.34 m wide, centred at +-0.62 m, standing 0.725 m in front of the machine
# centre. Their four vertical edges are what the robot triangulates from.
PILASTER_EDGE_X = (-0.79, -0.45, 0.45, 0.79)
FACADE_OFFSET = 0.725


def facade_landmarks(letter):
    """World (x, y) of the four pilaster edges of machine `letter`."""
    x, y, row = SHELVES[letter]
    yf = y - FACADE_OFFSET if row == "TOP" else y + FACADE_OFFSET
    return [(x + dx, yf) for dx in PILASTER_EDGE_X]


# ---------------------------------------------------------------------------
# Multi-robot layout
# ---------------------------------------------------------------------------
# Each robot parks at its own spot in the west end of the aisle when idle, so
# nobody blocks the lane or the packing station. (The old world left robots 1
# and 2 in the top corners behind machines A and D, where no path could reach
# them.)
PARK_SPOTS = {
    "robot0": (-4.5, 0.0),
    "robot1": (-5.2, 0.9),
    "robot2": (-5.2, -0.9),
}

# The packing station is ONE slot (PACKING_POSITION). Robots carrying an item
# wait at these numbered spots until the fleet manager says PACK_GO.
PACK_WAIT_SPOTS = [(3.0, 0.0), (3.0, 1.0), (3.0, -1.0)]


def park_spot(robot_name):
    return PARK_SPOTS.get(robot_name, START_POSITION)
