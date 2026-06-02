import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

from matplotlib.path import Path
from time import time

class Node:
    def __init__(self, coords, parent=None):
        self.coords = np.array(coords)
        self.parent = parent

MAP_BOUNDS = [0, 100, 0, 100]

OBSTACLE_RECT = patches.Rectangle((-2, -2), MAP_BOUNDS[1]+0.01, MAP_BOUNDS[3]+0.01, edgecolor='white', fill=False)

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
    x_near = T[0][nearest_idx]

    return x_near

def find_stopping_state(c_near: Node, c_rand: Node, e, p):

    vector_c = np.array(c_rand.coords - c_near.coords)

    vector_c_norm = vector_c / np.linalg.norm(vector_c) * e

    next_c_coords = c_near.coords + vector_c_norm

    #print(np.linalg.norm(c_rand.coords - next_c_coords) > p,
          #is_intervening(Path([c_near.coords, next_c_coords])))

    if np.linalg.norm(c_rand.coords - next_c_coords) > e and \
        not is_intervening(Path([c_near.coords, next_c_coords])):
        return Node(next_c_coords)
    else:
        return c_near



def RRT(c_init, c_goal, N_steps, N_extend, p, e):

    T = [[c_init], []]
    step = 0
    success = False
    overall_time = 0

    while step < N_steps and success == False:
        t_1 = time()
        if step % N_extend != 0:
            coord_rand = np.random.uniform([MAP_BOUNDS[0], MAP_BOUNDS[2]],
                                           [MAP_BOUNDS[1], MAP_BOUNDS[3]])
            c_rand = Node(coord_rand)
        else:
            c_rand = c_goal

        c_near = nearest_neighbour(c_rand, T)
        c_new  = find_stopping_state(c_near, c_rand, e, p)

        t_2 = time()

        overall_time += t_2 - t_1

        if c_new != c_near:
            c_new.parent = c_near
            T[0].append(c_new)
            T[1].append([c_near, c_new])
            success = np.linalg.norm(c_new.coords - c_goal.coords) <= (e * 1.5) * \
                np.bool(not is_intervening(Path([c_new.coords, c_goal.coords])))

            ax.plot(c_near.coords[0], c_near.coords[1], 'ko', markersize=3, zorder=5)
            ax.plot(c_new.coords[0], c_new.coords[1], 'ko', markersize=3, zorder=5)
            ax.plot([c_new.coords[0], c_new.parent.coords[0]],
                    [c_new.coords[1], c_new.parent.coords[1]], 'b', markersize=3, zorder=1)

            plt.pause(0.05)

        step += 1

    return success, T, step, overall_time


c_init = Node((0.0, 0.0))
c_goal = Node((95.0, 95.0))


from maps import maps

selected_map = maps[2]
for selected_map in maps:
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_xlim(MAP_BOUNDS[0], MAP_BOUNDS[1])
    ax.set_ylim(MAP_BOUNDS[2], MAP_BOUNDS[3])

    OBSTACLES = selected_map

    for obstacle in selected_map:
        ax.add_patch(obstacle)

    ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
    ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)

    success, T, steps, times = RRT(c_init, c_goal, N_steps=15000, N_extend=5, p=10, e = 5)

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

        while cur_node.parent is not None:
            ax.plot([cur_node.coords[0], cur_node.parent.coords[0]],
                    [cur_node.coords[1], cur_node.parent.coords[1]], 'r', markersize=10, zorder=1, linewidth=3)
            overall_distance += np.linalg.norm(cur_node.coords - cur_node.parent.coords)

            cur_node = cur_node.parent
            plt.pause(0.05)

    print('Длина пути: ', overall_distance)
    print('Шагов сделано: ', steps)
    print("Время: ", times)

    plt.show()

