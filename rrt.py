"""
RRT (Rapidly-exploring Random Tree) yol planlama algoritması.

Sürekli (continuous) 2D uzayda, rastgele örnekleme yaparak başlangıçtan
hedefe doğru bir arama ağacı büyütür. Yüksek boyutlu / karmaşık engelli
ortamlarda A*'a göre daha ölçeklenebilir bir alternatiftir.
"""
from __future__ import annotations

import math
import random

Point = tuple[float, float]
Circle = tuple[float, float, float]  # (x, y, radius)


class RRTNode:
    __slots__ = ("point", "parent")

    def __init__(self, point: Point, parent: "RRTNode | None" = None):
        self.point = point
        self.parent = parent


def distance(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def collides(p: Point, obstacles: list[Circle]) -> bool:
    return any(distance(p, (ox, oy)) <= r for ox, oy, r in obstacles)


def steer(from_point: Point, to_point: Point, step_size: float) -> Point:
    d = distance(from_point, to_point)
    if d <= step_size:
        return to_point
    theta = math.atan2(to_point[1] - from_point[1], to_point[0] - from_point[0])
    return (from_point[0] + step_size * math.cos(theta), from_point[1] + step_size * math.sin(theta))


def rrt(
    start: Point,
    goal: Point,
    bounds: tuple[float, float, float, float],
    obstacles: list[Circle],
    step_size: float = 1.0,
    goal_sample_rate: float = 0.1,
    max_iters: int = 5000,
    goal_tolerance: float = 1.0,
    seed: int | None = 42,
) -> list[Point] | None:
    """RRT ile başlangıçtan hedefe bir yol arar. Bulunamazsa None döner.

    bounds: (min_x, max_x, min_y, max_y)
    obstacles: [(x, y, yarıçap), ...] şeklinde dairesel engeller
    """
    rng = random.Random(seed)
    min_x, max_x, min_y, max_y = bounds

    nodes = [RRTNode(start)]

    for _ in range(max_iters):
        if rng.random() < goal_sample_rate:
            sample = goal
        else:
            sample = (rng.uniform(min_x, max_x), rng.uniform(min_y, max_y))

        nearest = min(nodes, key=lambda n: distance(n.point, sample))
        new_point = steer(nearest.point, sample, step_size)

        if collides(new_point, obstacles):
            continue

        new_node = RRTNode(new_point, parent=nearest)
        nodes.append(new_node)

        if distance(new_point, goal) <= goal_tolerance:
            return _reconstruct(new_node)

    return None


def _reconstruct(node: RRTNode) -> list[Point]:
    path = []
    current: RRTNode | None = node
    while current is not None:
        path.append(current.point)
        current = current.parent
    path.reverse()
    return path
