"""
planner.py
----------
Grid-based A* planner + waypoint compression.

This module only knows about the occupancy grid from warehouse_map.py -
it has no idea a "robot" exists. That separation is what lets the exact
same planner be reused by every robot later (Stage 13+).
"""

import heapq
import math

from warehouse_map import (
    GRID_WIDTH, GRID_HEIGHT, GRID_SIZE,
    world_to_grid, grid_to_world, build_occupancy_grid,
)


ROBOT_BLOCK_RADIUS = 0.75   # m


def heuristic(a, b):
    # Manhattan distance - admissible and cheap on a 4-connected grid.
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar_grid(start_world, goal_world, grid=None, obstacles=None):
    """Returns a list of world (x, y) points along the shortest
    collision-free path (dense, one point per grid cell), or [] if no
    path exists."""
    if grid is None:
        grid = build_occupancy_grid()
    else:
        grid = [row[:] for row in grid]

    start = world_to_grid(*start_world)
    goal = world_to_grid(*goal_world)

    # Other robots are temporary obstacles: block every cell whose centre is within
    # ROBOT_BLOCK_RADIUS of them (robot half-width 0.25 + margin + position latency).
    if obstacles:
        for ox, oy in obstacles:
            ogx, ogy = world_to_grid(ox, oy)
            reach = int(ROBOT_BLOCK_RADIUS / GRID_SIZE) + 1
            for gy in range(max(0, ogy - reach), min(GRID_HEIGHT, ogy + reach + 1)):
                for gx in range(max(0, ogx - reach), min(GRID_WIDTH, ogx + reach + 1)):
                    cx, cy = grid_to_world(gx, gy)
                    if math.hypot(cx - ox, cy - oy) <= ROBOT_BLOCK_RADIUS:
                        grid[gy][gx] = 1
        # never trap ourselves: free the cells right around our own start
        for gy in range(max(0, start[1] - 1), min(GRID_HEIGHT, start[1] + 2)):
            for gx in range(max(0, start[0] - 1), min(GRID_WIDTH, start[0] + 2)):
                cx, cy = grid_to_world(gx, gy)
                if math.hypot(cx - start_world[0], cy - start_world[1]) <= 0.45:
                    grid[gy][gx] = 0

    # The robot is already standing at `start`, and needs to reach `goal`
    # exactly - both must be traversable even if they fall just inside the
    # inflated safety margin.
    grid[start[1]][start[0]] = 0
    grid[goal[1]][goal[0]] = 0

    open_set = [(heuristic(start, goal), start)]
    came_from = {}
    g_score = {start: 0}
    closed = set()

    while open_set:
        _, current = heapq.heappop(open_set)
        if current in closed:
            continue
        closed.add(current)

        if current == goal:
            path = [current]
            while path[-1] in came_from:
                path.append(came_from[path[-1]])
            path.reverse()
            return [grid_to_world(gx, gy) for gx, gy in path]

        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = current[0] + dx, current[1] + dy
            if not (0 <= nx < GRID_WIDTH and 0 <= ny < GRID_HEIGHT):
                continue
            if grid[ny][nx] == 1:
                continue
            neighbor = (nx, ny)
            tentative_g = g_score[current] + 1
            if neighbor not in g_score or tentative_g < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f, neighbor))

    return []


def compress_path(path, actual_start):
    """Collapse a dense grid path into waypoints only at direction
    changes, so the robot drives straight line segments instead of
    stopping at every single grid cell."""
    if not path:
        return []

    waypoints = [actual_start]
    prev_dir = None
    for i in range(1, len(path)):
        dx = round((path[i][0] - path[i - 1][0]) / GRID_SIZE)
        dy = round((path[i][1] - path[i - 1][1]) / GRID_SIZE)
        direction = (dx, dy)
        if prev_dir is not None and direction != prev_dir:
            waypoints.append(path[i - 1])
        prev_dir = direction
    waypoints.append(path[-1])

    cleaned = [waypoints[0]]
    for p in waypoints[1:]:
        if math.hypot(p[0] - cleaned[-1][0], p[1] - cleaned[-1][1]) > 0.15:
            cleaned.append(p)
    return cleaned


def plan_path(start_world, goal_world, obstacles=None):
    """Convenience wrapper used by task_manager.py: plan + compress in
    one call. Returns a list of waypoints starting at `start_world`."""
    raw = astar_grid(start_world, goal_world, obstacles=obstacles)
    if not raw:
        return []
    return compress_path(raw, start_world)
