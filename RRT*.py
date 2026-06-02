import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import sys

from matplotlib.path import Path
from time import time

paused = False

class Node:
    def __init__(self, coords, cost, parent=None):
        self.coords = np.array(coords)
        self.parent = parent
        self.cost = cost

MAP_BOUNDS = [0, 100, 0, 100]

OBSTACLE_RECT = patches.Rectangle((-2, -2), MAP_BOUNDS[1]+0.01, MAP_BOUNDS[3]+0.01, edgecolor='white', fill=False)

def on_press(event):
    print('press', event.key)
    sys.stdout.flush()
    global paused
    paused = True

def is_intervening(line: Path):

    #print(line.vertices)

    for OBSTACLE in OBSTACLES:

        bbox = OBSTACLE.get_bbox()

        if line.intersects_bbox(bbox):
            return True

    return False

def nearest_neighbour(node: Node, T):

    node_coords = np.array([n.coords for n in T[0]])
    distances = np.linalg.norm(node_coords - node.coords, axis=1)
    nearest_idx = np.argmin(distances)
    c_near = T[0][nearest_idx]

    return c_near

def find_stopping_state(c_near: Node, c_rand: Node, e, p):

    vector_c = np.array(c_rand.coords - c_near.coords)

    vector_c_norm = vector_c / np.linalg.norm(vector_c) * e

    next_c_coords = c_near.coords + vector_c_norm

    #print(np.linalg.norm(c_rand.coords - next_c_coords) > p,
          #is_intervening(Path([c_near.coords, next_c_coords])))

    if np.linalg.norm(c_rand.coords - next_c_coords) > e and \
        not is_intervening(Path([c_near.coords, next_c_coords])):
        return Node(next_c_coords, 0)
    else:
        return c_near


def choose_parent(T, c_new, c_near, p):

    all_c = T[0]
    c_near_many = []
    for c_n in all_c:
        if np.linalg.norm(c_n.coords - c_new.coords) <= (p * 2) * \
                np.bool(not is_intervening(Path([c_new.coords, c_n.coords]))):
            c_near_many.append(c_n)
    c_near_many.append(c_near)

    node_costs = np.array([n.cost for n in c_near_many])
    #distances = np.linalg.norm(node_coords - c_new.coords, axis=1)
    nearest_idx = np.argmin(node_costs)
    c_nearest = c_near_many[nearest_idx]

    c_new.parent = c_nearest
    c_new.cost = np.round(c_nearest.cost + np.linalg.norm(c_nearest.coords - c_new.coords), 2)

    c_near_many.remove(c_nearest)

    for c_n in c_near_many:
        if c_n.cost > np.round(c_new.cost + np.linalg.norm(c_n.coords - c_new.coords), 2):
            c_n.parent = c_new
            c_n.cost = np.round(c_new.cost + np.linalg.norm(c_n.coords - c_new.coords), 2)

    return c_nearest



def RRT_aster(c_init, c_goal, N_steps, N_extend, p, e):

    T = [[c_init], []]
    step = 0
    success = False
    overall_time = 0

    while step < N_steps and success == False:
        t_1 = time()
        if step % N_extend != 0:
            coord_rand = np.random.uniform([MAP_BOUNDS[0], MAP_BOUNDS[2]],
                                           [MAP_BOUNDS[1], MAP_BOUNDS[3]])
            c_rand = Node(coord_rand, 0)
        else:
            c_rand = c_goal

        c_near = nearest_neighbour(c_rand, T)
        c_new  = find_stopping_state(c_near, c_rand, e, p)

        global paused
        if paused:
            plt.pause(20)
            paused = False

        if c_new != c_near:

            c_min = choose_parent(T, c_new, c_near, p)

            T[0].append(c_new)
            T[1] = []
            for node in T[0]:
                if node.parent is not None:
                    # node.cost = node.parent.cost + 1
                    T[1].append([node.parent, node])
            T[1].append([c_min, c_new])
            success = np.linalg.norm(c_new.coords - c_goal.coords) <= p * \
                np.bool(not is_intervening(Path([c_new.coords, c_goal.coords])))

            t_2 = time()

            overall_time += t_2 - t_1

            for l in ax.lines[:]:
                l.remove()
            for t in ax.texts[:]:
                t.remove()

            for c_prev, c_cur in T[1]:
                ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
                ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)
                ax.text(c_prev.coords[0], c_prev.coords[1], f'{c_prev.cost}', zorder=6)
                ax.text(c_cur.coords[0], c_cur.coords[1], f'{c_cur.cost}', zorder=6)
                ax.plot(c_prev.coords[0], c_prev.coords[1], 'ko', markersize=3, zorder=5)
                ax.plot(c_cur.coords[0], c_cur.coords[1], 'ko', markersize=3, zorder=5)
                ax.plot([c_cur.coords[0], c_prev.coords[0]],
                        [c_cur.coords[1], c_prev.coords[1]], 'b', markersize=3, zorder=1)

            plt.pause(0.05)

        step += 1

    return success, T, step, overall_time


c_init = Node((0.0, 0.0), 0)
c_goal = Node((95.0, 95.0), 0)

# fig, ax = plt.subplots(figsize=(8, 8))
# fig.canvas.mpl_connect('key_press_event', on_press)
# ax.set_xlim(MAP_BOUNDS[0], MAP_BOUNDS[1])
# ax.set_ylim(MAP_BOUNDS[2], MAP_BOUNDS[3])

from maps import maps

selected_map = maps[3]
for selected_map in maps:
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_xlim(MAP_BOUNDS[0], MAP_BOUNDS[1])
    ax.set_ylim(MAP_BOUNDS[2], MAP_BOUNDS[3])
    OBSTACLES = selected_map

    for obstacle in selected_map:
        ax.add_patch(obstacle)

    success, T, steps, times = RRT_aster(c_init, c_goal, N_steps=15000, N_extend=50, p=10, e = 5)

    if success:
        print('УСПЕХ')
    else:
        print("ПРОВАЛ")

    last_c = T[0][-1]
    overall_distance = 0

    if success:
        ax.plot([c_goal.coords[0], last_c.coords[0]],
                [c_goal.coords[1], last_c.coords[1]], 'r', markersize=10, zorder=1, linewidth=3)

        cur_node = last_c

        while cur_node.parent != None:
            ax.plot([cur_node.coords[0], cur_node.parent.coords[0]],
                    [cur_node.coords[1], cur_node.parent.coords[1]], 'r', markersize=10, zorder=1, linewidth=3)
            overall_distance += np.linalg.norm(cur_node.coords - cur_node.parent.coords)

            cur_node = cur_node.parent
            plt.pause(0.05)

    print('Длина пути: ', overall_distance)
    print('Шагов сделано: ', steps)
    print("Время: ", times)

    plt.show()
