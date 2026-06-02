import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

BG      = "#0f1117"
OBS_FC  = "#4a9eff"
OBS_EC  = "#6db8ff"
START_C = "#00ff88"
GOAL_C  = "#ff4466"

def rect(x, y, w, h):
    return patches.Rectangle(
        (x, y), w, h,
        linewidth=0.8, edgecolor=OBS_EC, facecolor=OBS_FC, alpha=0.85
    )


def map_maze():

    # ── Граница ──
    border_bottom = rect(0, -4, 100, 3)
    border_top = rect(0, 97, 100, 3)
    border_left = rect(-4, 0, 3, 100)
    border_right = rect(97, 0, 3, 100)

    # ── Горизонтальные стены ──
    h_wall_1a = rect(0, 20, 23, 3)  # y=20, левая секция
    h_wall_1b = rect(40, 20, 23, 3)  # y=20, правая секция
    h_wall_2a = rect(0, 40, 60, 3)  # y=40, левая секция
    h_wall_2b = rect(60, 40, 23, 3)  # y=40, правая секция
    h_wall_3a = rect(20, 60, 43, 3)  # y=60, левая секция
    h_wall_3b = rect(38, 60, 0, 3)  # y=60, правая секция
    h_wall_4a = rect(0, 80, 40, 3)  # y=80, левая секция
    h_wall_4b = rect(60, 80, 37, 3)  # y=80, правая секция

    # ── Вертикальные стены ──
    v_wall_col1_lo = rect(20, 0, 3, 0)  # колонна x=20, нижняя
    v_wall_col1_m1 = rect(20, 23, 3, 0)
    v_wall_col1_m2 = rect(20, 43, 3, 0)
    v_wall_col1_hi = rect(20, 63, 3, 0)
    v_wall_col2_lo = rect(40, 0, 3, 20)  # колонна x=40
    v_wall_col2_hi = rect(40, 43, 3, 0)
    v_wall_col3_lo = rect(80, 20, 3, 20)  # колонна x=60
    v_wall_col3_m = rect(60, 43, 3, 0)
    v_wall_col3_hi = rect(60, 63, 3, 17)
    v_wall_col4_lo = rect(80, 0, 3, 0)  # колонна x=80
    v_wall_col4_hi = rect(80, 43, 3, 20)

    obstacles = [
        border_bottom, border_top, border_left, border_right,
        h_wall_1a, h_wall_1b, h_wall_2a, h_wall_2b,
        h_wall_3a, h_wall_3b, h_wall_4a, h_wall_4b,
        v_wall_col1_lo, v_wall_col1_m1, v_wall_col1_m2, v_wall_col1_hi,
        v_wall_col2_lo, v_wall_col2_hi,
        v_wall_col3_lo, v_wall_col3_m, v_wall_col3_hi,
        v_wall_col4_lo, v_wall_col4_hi,
    ]

    return obstacles


def map_vertical_strips():

    gap = 12  # высота прохода

    strip_0 = rect(15, 3, 10, 100 - gap - 3)  # проход сверху
    strip_1 = rect(35, gap, 10, 100 - gap - 3)  # проход снизу
    strip_2 = rect(55, 3, 10, 100 - gap - 3)  # проход сверху
    strip_3 = rect(75, gap, 10, 100 - gap - 3)  # проход снизу

    obstacles = [strip_0, strip_1, strip_2, strip_3]

    return obstacles


def map_squares():
    rng = np.random.default_rng(42)

    sq = 8  # сторона квадрата

    sq_00 = rect(15 + rng.integers(-4, 5), 15 + rng.integers(-4, 5), sq, sq)
    sq_01 = rect(15 + rng.integers(-4, 5), 35 + rng.integers(-4, 5), sq, sq)
    sq_02 = rect(15 + rng.integers(-4, 5), 55 + rng.integers(-4, 5), sq, sq)
    sq_03 = rect(15 + rng.integers(-4, 5), 75 + rng.integers(-4, 5), sq, sq)

    sq_10 = rect(35 + rng.integers(-4, 5), 15 + rng.integers(-4, 5), sq, sq)
    sq_11 = rect(35 + rng.integers(-4, 5), 35 + rng.integers(-4, 5), sq, sq)
    sq_12 = rect(35 + rng.integers(-4, 5), 55 + rng.integers(-4, 5), sq, sq)
    sq_13 = rect(35 + rng.integers(-4, 5), 75 + rng.integers(-4, 5), sq, sq)

    sq_20 = rect(55 + rng.integers(-4, 5), 15 + rng.integers(-4, 5), sq, sq)
    sq_21 = rect(55 + rng.integers(-4, 5), 35 + rng.integers(-4, 5), sq, sq)
    sq_22 = rect(55 + rng.integers(-4, 5), 55 + rng.integers(-4, 5), sq, sq)
    sq_23 = rect(55 + rng.integers(-4, 5), 75 + rng.integers(-4, 5), sq, sq)

    sq_30 = rect(75 + rng.integers(-4, 5), 15 + rng.integers(-4, 5), sq, sq)
    sq_31 = rect(75 + rng.integers(-4, 5), 35 + rng.integers(-4, 5), sq, sq)
    sq_32 = rect(75 + rng.integers(-4, 5), 55 + rng.integers(-4, 5), sq, sq)
    sq_33 = rect(75 + rng.integers(-4, 5), 75 + rng.integers(-4, 5), sq, sq)

    obstacles = [
        sq_00, sq_01, sq_02, sq_03,
        sq_10, sq_11, sq_12, sq_13,
        sq_20, sq_21, sq_22, sq_23,
        sq_30, sq_31, sq_32, sq_33,
    ]

    return obstacles


def map_long_rects():

    bar_h1 = rect(5, 15, 55, 5)
    bar_h2 = rect(40, 30, 55, 5)
    bar_h3 = rect(5, 45, 55, 5)
    bar_h4 = rect(40, 60, 55, 5)
    bar_h5 = rect(5, 75, 55, 5)

    bar_v1 = rect(68, 5, 5, 40)
    bar_v2 = rect(80, 55, 5, 40)

    obstacles = [bar_h1, bar_h2, bar_h3, bar_h4, bar_h5, bar_v1, bar_v2]

    return obstacles


maps = [
    map_maze(),
    map_vertical_strips(),
    map_squares(),
    map_long_rects()
]
