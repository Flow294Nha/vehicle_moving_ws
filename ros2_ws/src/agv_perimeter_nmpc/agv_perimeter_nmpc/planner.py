"""Lightweight planar planner for the Gazebo Classic adaptation."""

from collections import deque
from dataclasses import dataclass
import heapq
import math


def point_in_convex_polygon(point, polygon):
    sign = 0.0
    for first, second in zip(polygon, polygon[1:] + polygon[:1]):
        cross = (
            (second[0] - first[0]) * (point[1] - first[1])
            - (second[1] - first[1]) * (point[0] - first[0])
        )
        if abs(cross) < 1e-12:
            continue
        current = 1.0 if cross > 0.0 else -1.0
        if sign == 0.0:
            sign = current
        elif current != sign:
            return False
    return True


@dataclass(frozen=True)
class PlanResult:
    path: list
    expanded_obstacle: list
    start: tuple
    goal: tuple

    def as_dict(self):
        return {
            "algorithm": "grid_astar_plus_line_of_sight",
            "path": self.path,
            "expanded_obstacle": self.expanded_obstacle,
            "start": self.start,
            "goal": self.goal,
            "path_length_m": path_length(self.path),
        }


def path_length(path):
    return sum(
        math.hypot(second[0] - first[0], second[1] - first[1])
        for first, second in zip(path, path[1:])
    )


def plan_path(
    profile,
    start,
    goal,
    resolution=0.10,
    bounds=(-10.0, -10.0, 12.0, 12.0),
    clearance=0.70,
):
    from agv_perimeter_nmpc.geometry import rectangle

    vehicle = profile["vehicle"]
    expanded = rectangle(
        vehicle["x"],
        vehicle["y"],
        vehicle["yaw"],
        vehicle["length"] + 2.0 * clearance,
        vehicle["width"] + 2.0 * clearance,
    )
    min_x, min_y, max_x, max_y = bounds
    width = int(math.ceil((max_x - min_x) / resolution))
    height = int(math.ceil((max_y - min_y) / resolution))

    def to_cell(x, y):
        return (
            min(width - 1, max(0, int((x - min_x) / resolution))),
            min(height - 1, max(0, int((y - min_y) / resolution))),
        )

    def to_pose(cell):
        return (
            min_x + (cell[0] + 0.5) * resolution,
            min_y + (cell[1] + 0.5) * resolution,
        )

    def clear(point):
        return not point_in_convex_polygon(point, expanded)

    start_cell = to_cell(start[0], start[1])
    goal_cell = to_cell(goal[0], goal[1])
    if not clear(to_pose(start_cell)):
        raise RuntimeError("AGV planning start intersects the inflated vehicle envelope")
    if not clear(to_pose(goal_cell)):
        raise RuntimeError("Staging goal intersects the inflated vehicle envelope")

    moves = (
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    )
    frontier = [(0.0, start_cell)]
    cost = {start_cell: 0.0}
    parent = {start_cell: None}
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal_cell:
            break
        for dx, dy, step in moves:
            neighbor = (current[0] + dx, current[1] + dy)
            if not (0 <= neighbor[0] < width and 0 <= neighbor[1] < height):
                continue
            if not clear(to_pose(neighbor)):
                continue
            if dx and dy:
                if not clear(to_pose((current[0] + dx, current[1]))):
                    continue
                if not clear(to_pose((current[0], current[1] + dy))):
                    continue
            candidate = cost[current] + step
            if candidate >= cost.get(neighbor, float("inf")):
                continue
            cost[neighbor] = candidate
            parent[neighbor] = current
            heuristic = math.hypot(
                goal_cell[0] - neighbor[0], goal_cell[1] - neighbor[1]
            )
            heapq.heappush(frontier, (candidate + heuristic, neighbor))

    if goal_cell not in parent:
        raise RuntimeError("No collision-free planar path to staging goal")

    cells = deque()
    current = goal_cell
    while current is not None:
        cells.appendleft(current)
        current = parent[current]
    raw = [(start[0], start[1])] + [
        to_pose(cell) for cell in list(cells)[1:]
    ]
    raw.append((goal[0], goal[1]))

    def line_clear(first, second):
        distance = math.hypot(second[0] - first[0], second[1] - first[1])
        count = max(1, int(math.ceil(distance / (resolution * 0.5))))
        return all(
            clear(
                (
                    first[0] + (second[0] - first[0]) * index / count,
                    first[1] + (second[1] - first[1]) * index / count,
                )
            )
            for index in range(count + 1)
        )

    simplified = [raw[0]]
    index = 1
    while index < len(raw):
        farthest = index
        for candidate in range(index + 1, len(raw)):
            if line_clear(simplified[-1], raw[candidate]):
                farthest = candidate
            else:
                break
        simplified.append(raw[farthest])
        index = farthest + 1

    return PlanResult(
        path=[(float(x), float(y)) for x, y in simplified],
        expanded_obstacle=[(float(x), float(y)) for x, y in expanded],
        start=(float(start[0]), float(start[1])),
        goal=(float(goal[0]), float(goal[1])),
    )
