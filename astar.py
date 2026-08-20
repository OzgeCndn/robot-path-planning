"""
A* (A-star) yol planlama algoritması.

Izgara (grid) tabanlı bir haritada, engellerden kaçınarak başlangıç
noktasından hedef noktasına en kısa yolu bulur. Mobil robotlarda klasik
bir global yol planlama yöntemidir.
"""
from __future__ import annotations

import heapq
from typing import Iterable

Point = tuple[int, int]


def heuristic(a: Point, b: Point) -> float:
    """Öklid mesafesi (admissible heuristic)."""
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def neighbors(node: Point, grid: list[list[int]]) -> Iterable[Point]:
    rows, cols = len(grid), len(grid[0])
    x, y = node
    candidates = [
        (x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1),
        (x + 1, y + 1), (x - 1, y - 1), (x + 1, y - 1), (x - 1, y + 1),
    ]
    for nx, ny in candidates:
        if 0 <= nx < rows and 0 <= ny < cols and grid[nx][ny] == 0:
            yield (nx, ny)


def astar(grid: list[list[int]], start: Point, goal: Point) -> list[Point] | None:
    """Grid üzerinde A* ile en kısa yolu döndürür. Yol yoksa None döner.

    grid: 0 = boş hücre, 1 = engel
    """
    open_set: list[tuple[float, Point]] = [(0.0, start)]
    came_from: dict[Point, Point] = {}
    g_score: dict[Point, float] = {start: 0.0}
    visited: set[Point] = set()

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            return _reconstruct_path(came_from, current)

        if current in visited:
            continue
        visited.add(current)

        for neighbor in neighbors(current, grid):
            step_cost = heuristic(current, neighbor)
            tentative_g = g_score[current] + step_cost
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score = tentative_g + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f_score, neighbor))

    return None


def _reconstruct_path(came_from: dict[Point, Point], current: Point) -> list[Point]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path
