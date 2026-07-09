"""APF-RRT path planner (RRT + artificial potential field in one module).

Implements the algorithm from the Innovation section of the design report: an
RRT explores free space quickly while a potential field biases each extension
toward the goal and away from obstacles.

Demo:  python -m src.path_planning
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field


# --- Map & geometry --------------------------------------------------------

@dataclass
class Obstacle:
    x: float
    y: float
    radius: float

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return math.hypot(x - self.x, y - self.y) <= self.radius + margin


@dataclass
class Map2D:
    width: float
    height: float
    obstacles: list[Obstacle] = field(default_factory=list)

    def is_free(self, x: float, y: float, margin: float = 0.0) -> bool:
        if not (0 <= x <= self.width and 0 <= y <= self.height):
            return False
        return not any(o.contains(x, y, margin) for o in self.obstacles)

    def collision_free(self, a, b, step: float = 0.5, margin: float = 0.0) -> bool:
        """True if the straight segment a->b avoids every obstacle."""
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        for i in range(n + 1):
            t = i / n
            if not self.is_free(a[0] + t * (b[0] - a[0]),
                                a[1] + t * (b[1] - a[1]), margin):
                return False
        return True


# --- Potential field -------------------------------------------------------

class PotentialField:
    """Attractive goal + repulsive obstacles. Lower potential is better."""

    def __init__(self, world: Map2D, goal, k_att=1.0, k_rep=100.0, influence=8.0):
        self.world, self.goal = world, goal
        self.k_att, self.k_rep, self.influence = k_att, k_rep, influence

    def field(self, x: float, y: float) -> float:
        d = math.hypot(x - self.goal[0], y - self.goal[1])
        u = 0.5 * self.k_att * d * d
        for o in self.world.obstacles:
            do = max(math.hypot(x - o.x, y - o.y) - o.radius, 1e-3)
            if do < self.influence:
                u += 0.5 * self.k_rep * (1.0 / do - 1.0 / self.influence) ** 2
        return u

    def descent_direction(self, x: float, y: float, eps: float = 0.1):
        """Unit vector pointing downhill (toward lower potential)."""
        gx = (self.field(x + eps, y) - self.field(x - eps, y)) / (2 * eps)
        gy = (self.field(x, y + eps) - self.field(x, y - eps)) / (2 * eps)
        mag = math.hypot(gx, gy)
        return (0.0, 0.0) if mag < 1e-9 else (-gx / mag, -gy / mag)


# --- APF-RRT planner -------------------------------------------------------

@dataclass
class _Node:
    x: float
    y: float
    parent: "_Node | None" = None


def apf_rrt(world: Map2D, start, goal, step=2.0, goal_bias=0.15,
            goal_tol=2.0, apf_weight=0.6, margin=1.0, max_iters=5000, seed=None):
    """Plan a path from start to goal. Returns list of (x, y) waypoints or None."""
    if seed is not None:
        random.seed(seed)
    if not world.is_free(*start, margin) or not world.is_free(*goal, margin):
        raise ValueError("Start or goal lies inside an obstacle margin.")

    field_ = PotentialField(world, goal)
    nodes = [_Node(*start)]

    for _ in range(max_iters):
        sample = goal if random.random() < goal_bias else (
            random.uniform(0, world.width), random.uniform(0, world.height))
        near = min(nodes, key=lambda n: math.hypot(n.x - sample[0], n.y - sample[1]))

        # Blend the RRT direction toward the sample with the APF downhill direction.
        dx, dy = sample[0] - near.x, sample[1] - near.y
        d = math.hypot(dx, dy) or 1.0
        ax, ay = field_.descent_direction(near.x, near.y)
        bx = (1 - apf_weight) * dx / d + apf_weight * ax
        by = (1 - apf_weight) * dy / d + apf_weight * ay
        bmag = math.hypot(bx, by) or 1.0
        nx, ny = near.x + step * bx / bmag, near.y + step * by / bmag

        if not world.collision_free((near.x, near.y), (nx, ny), margin=margin):
            continue
        node = _Node(nx, ny, near)
        nodes.append(node)

        if math.hypot(nx - goal[0], ny - goal[1]) <= goal_tol:
            path, n = [], _Node(*goal, node)
            while n:
                path.append((n.x, n.y))
                n = n.parent
            return path[::-1]
    return None


def path_length(path) -> float:
    return sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
               for i in range(len(path) - 1))


if __name__ == "__main__":
    world = Map2D(50, 50, [Obstacle(20, 20, 6), Obstacle(30, 35, 5), Obstacle(12, 38, 4)])
    p = apf_rrt(world, (2, 2), (46, 46), seed=42)
    if p is None:
        print("No path found.")
    else:
        print(f"Path: {len(p)} waypoints, length {path_length(p):.1f} m")
        for i, (x, y) in enumerate(p):
            print(f"  {i:2d}: ({x:6.2f}, {y:6.2f})")
