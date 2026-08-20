"""
A* ve RRT algoritmalarını örnek senaryolarda çalıştırıp sonuçları
konsola yazdıran demo betiği.

Çalıştırmak için:
    python demo.py
"""
from astar import astar
from rrt import rrt


def run_astar_demo() -> None:
    print("=== A* Demo (10x10 grid) ===")
    grid = [[0] * 10 for _ in range(10)]
    # Dikey bir duvar engeli oluştur (ortada bir geçit bırakarak)
    for row in range(10):
        if row != 5:
            grid[row][4] = 1

    start, goal = (0, 0), (9, 9)
    path = astar(grid, start, goal)

    if path is None:
        print("Yol bulunamadı!")
    else:
        print(f"Başlangıç: {start} -> Hedef: {goal}")
        print(f"Yol uzunluğu: {len(path)} adım")
        print(f"Yol: {path}")


def run_rrt_demo() -> None:
    print("\n=== RRT Demo (50x50 sürekli uzay) ===")
    start, goal = (0.0, 0.0), (45.0, 45.0)
    obstacles = [(20.0, 20.0, 8.0), (30.0, 10.0, 5.0), (10.0, 35.0, 6.0)]
    bounds = (0.0, 50.0, 0.0, 50.0)

    path = rrt(start, goal, bounds, obstacles, step_size=2.0, max_iters=5000)

    if path is None:
        print("Yol bulunamadı!")
    else:
        print(f"Başlangıç: {start} -> Hedef: {goal}")
        print(f"Ağaçtaki yol uzunluğu: {len(path)} nokta")
        print(f"İlk 3 nokta: {path[:3]}")
        print(f"Son 3 nokta: {path[-3:]}")


if __name__ == "__main__":
    run_astar_demo()
    run_rrt_demo()
