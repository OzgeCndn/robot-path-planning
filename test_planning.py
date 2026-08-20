"""A* ve RRT için temel doğruluk testleri (pytest ile çalıştırılabilir)."""
from astar import astar
from rrt import rrt


def test_astar_finds_path_in_open_grid():
    grid = [[0] * 5 for _ in range(5)]
    path = astar(grid, (0, 0), (4, 4))
    assert path is not None
    assert path[0] == (0, 0)
    assert path[-1] == (4, 4)


def test_astar_returns_none_when_goal_is_blocked():
    grid = [[0] * 3 for _ in range(3)]
    grid[0][2] = 1
    grid[1][2] = 1
    grid[2][2] = 1
    path = astar(grid, (0, 0), (2, 2))
    assert path is None


def test_astar_avoids_obstacles():
    grid = [[0] * 5 for _ in range(5)]
    for row in range(4):
        grid[row][2] = 1
    path = astar(grid, (0, 0), (4, 4))
    assert path is not None
    for x, y in path:
        assert grid[x][y] == 0


def test_rrt_finds_path_without_obstacles():
    path = rrt((0.0, 0.0), (10.0, 10.0), (0.0, 20.0, 0.0, 20.0), obstacles=[], step_size=2.0)
    assert path is not None
    assert path[0] == (0.0, 0.0)
    assert path[-1] == (10.0, 10.0)


def test_rrt_avoids_obstacles():
    obstacles = [(5.0, 5.0, 3.0)]
    path = rrt((0.0, 0.0), (10.0, 10.0), (0.0, 20.0, 0.0, 20.0), obstacles=obstacles, step_size=1.0)
    assert path is not None
    for point in path:
        assert all(
            ((point[0] - ox) ** 2 + (point[1] - oy) ** 2) ** 0.5 > r
            for ox, oy, r in obstacles
        )
