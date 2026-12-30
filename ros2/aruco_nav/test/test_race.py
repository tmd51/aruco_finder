"""Race planner checks, no robot:  python3 -m pytest test"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..')]
from aruco_nav.race import best_plan                       # noqa: E402

V = [0, 1, 2, 5, 10]                                         # HOME, tags 1-4


def test_shuttles_the_ten_and_its_neighbour():
    # 4 and 1 close together, far from 2 and 3 (like Tom's 0.7 survey)
    T = [[0, 14, 40, 45, 25], [14, 0, 30, 30, 13], [40, 30, 0, 16, 50], [45, 30, 16, 0, 54], [26, 13, 50, 54, 0]]
    pts, route = best_plan(T, 0, 0, 144, V)
    assert route[-1] == 0 and pts == 45 and route.count(4) == 4


def test_never_the_same_tag_twice_in_a_row():
    T = [[0, 5, 50, 50, 50]] + [[5, 0, 50, 50, 50]] + [[50] * 5] * 3
    pts, route = best_plan(T, 0, 0, 60, V)
    assert all(a != b for a, b in zip([0] + route, route))
    assert pts == 6                                         # H>1>H six times: 1 point each trip


def test_bonus_for_all_four_then_home():
    T = [[0 if i == j else 10 for j in range(5)] for i in range(5)]
    pts, route = best_plan(T, 0, 0, 50, [0, 1, 1, 1, 1])     # equal tags: the +3 decides
    assert pts == 4 + 3 and sorted(route[:-1]) == [1, 2, 3, 4] and route[-1] == 0
    pts, route = best_plan(T, 0, 0, 50, V)                  # real values: 3 > 4 > 3 > 4 beats it
    assert pts == 30


def test_nothing_when_no_time():
    T = [[0, 80, 80, 80, 80]] + [[80] * 5] * 4
    assert best_plan(T, 0, 0, 144, V) == (0, [])
