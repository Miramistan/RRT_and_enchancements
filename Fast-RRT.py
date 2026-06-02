import numpy as np
import resource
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

soft, hard = resource.getrlimit(resource.RLIMIT_AS)
resource.setrlimit(resource.RLIMIT_AS, (1024 * 1024 * 1024 * 3, hard))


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

def find_stopping_state(c_near: Node, c_rand: Node, e):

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

def is_explored(c_rand, T, e):

    for node in T[0]:
        if np.linalg.norm(c_rand.coords - node.coords) < e:
            return True

    return False

def fastSample(T, e):
    coord_rand = np.random.uniform([MAP_BOUNDS[0], MAP_BOUNDS[2]],
                                   [MAP_BOUNDS[1], MAP_BOUNDS[3]])
    c_rand = Node(coord_rand)
    counter = 0

    while is_explored(c_rand, T, e) and counter <= 5:
        coord_rand = np.random.uniform([MAP_BOUNDS[0], MAP_BOUNDS[2]],
                                       [MAP_BOUNDS[1], MAP_BOUNDS[3]])
        c_rand = Node(coord_rand)

        counter += 1

    return c_rand

def randomSteer(c_near, c_rand, e):
    vector_c = np.array(c_rand.coords - c_near.coords)

    vector_c_norm = vector_c / np.linalg.norm(vector_c) * e

    next_c_coords = c_near.coords + vector_c_norm

    if np.linalg.norm(c_rand.coords - next_c_coords) > e and \
            not is_intervening(Path([c_near.coords, next_c_coords])):
        return Node(next_c_coords)
    elif is_intervening(Path([c_near.coords, next_c_coords])):
        tries = 0

        while is_intervening(Path([c_near.coords, next_c_coords])) and tries <= 0:
            init_angle = np.acos(vector_c_norm[0] / e)
            rand_angle = np.random.uniform(low=(init_angle - np.pi / 2),
                                           high=(init_angle + np.pi / 2))

            vector_rand_norm = np.array([np.cos(rand_angle), np.sin(rand_angle)]) * e

            next_c_coords = c_near.coords + vector_rand_norm

            tries += 1

        if tries > 0:
            return c_near
        else:
            return Node(next_c_coords)
    else:
        return c_near

def improvedRRT(c_init, c_goal, N_steps, N_extend, e):

    T = [[c_init], []]
    step = 0
    success = False
    # times_check = []

    while step < N_steps and success == False:
        # t_1 = time()
        if step % N_extend != 0:
            c_rand = fastSample(T, e)
        else:
            c_rand = c_goal
        # t_2 = time()

        # t_3 = time()
        c_near = nearest_neighbour(c_rand, T)
        # t_4 = time()
        # t_5 = time()
        c_new = randomSteer(c_near, c_rand, e)
        # t_6 = time()

        if c_new != c_near:
            c_new.parent = c_near
            T[0].append(c_new)
            T[1].append([c_near, c_new])
            success = np.linalg.norm(c_new.coords - c_goal.coords) <= (e / 2) * \
                      np.bool(not is_intervening(Path([c_new.coords, c_goal.coords])))

        step += 1

        # times_check.append([t_2 - t_1, t_4 - t_3, t_6 - t_5])

    # times_summary = []
    # for time_ in times_check:
    #     times_summary.append(time_.index(max(time_)))
    #
    #
    # print(np.unique(times_summary, return_counts=True))

    return success, T, step

def cost_path(P):

    cost = 0

    for i in range(len(P) - 1):
        cost += np.linalg.norm(P[i].coords - P[i+1].coords)

    return cost


def pathFusion(P_best, P_new, fusion_border):

    intersections = []

    for node_best in P_best:
        for node_new in P_new:
            if np.linalg.norm(node_best.coords - node_new.coords) < fusion_border:
                intersections.append([node_best, node_new])

    for k in range(len(intersections) - 1):
        start_best, start_new = intersections[k]
        end_best, end_new = intersections[k + 1]

        try:
            start_best_index, start_new_index = P_best.index(start_best), P_new.index(start_new)
            end_best_index, end_new_index = P_best.index(end_best), P_new.index(end_new)
        except ValueError:
            continue

        if start_best.parent is not None and \
                 is_intervening(Path([start_best.parent.coords, start_new.coords])):
            continue
        if is_intervening(Path([end_best.coords, end_new.parent.coords])):
            continue


        Path_opt = P_best[start_best_index : end_best_index]
        Path_new = P_new[start_new_index : end_new_index]

        if cost_path(Path_opt) > cost_path(Path_new):
            P_best[start_best_index : end_best_index] = P_new[start_new_index : end_new_index]

        for cur_node in range(1, len(P_best)):
            P_best[cur_node].parent = P_best[cur_node - 1]

    return P_best, intersections

def generate_line(point1, point2, e):

    subpath = [point1]

    vector_c = np.array(point2.coords - point1.coords)
    vector_c_norm = vector_c / np.linalg.norm(vector_c) * e
    new_node_coords = point1.coords + vector_c_norm

    while np.linalg.norm(new_node_coords - point2.coords) > e:
        subpath.append(Node(new_node_coords))

        new_node_coords += vector_c_norm

    subpath.append(point2)

    return subpath

def pathFineTuning(P, e):

    P_tuning = []
    if len(P) > 6:
        step_po_step = int(np.random.uniform(2, len(P) / 4))
        offset_step = int(np.random.uniform(0, step_po_step))
        last_index = 0

        P_tuning.extend(P[:offset_step])

        for index in range(offset_step, len(P) - step_po_step, step_po_step):
            node_first = P[index]
            node_second = P[index + step_po_step - 1]

            if not is_intervening(Path([node_first.coords, node_second.coords])):
                subpath = generate_line(node_first, node_second, e)
                P_tuning.extend(subpath)
            else:
                subpath = P[index : index + step_po_step]
                P_tuning.extend(subpath)

            last_index = index + step_po_step

        P_tuning.extend(P[last_index:])

        for c_cur in range(len(P_tuning) - 1):
            c_prev = P_tuning[c_cur + 1]
            c_cur = P_tuning[c_cur]

            c_prev.parent = c_cur

            if c_prev == c_cur:
                print(c_prev.coords)


    else:
        return P

    return P_tuning


def RRT(c_init, c_goal, N_steps, impr_steps, N_extend, e):

    success = False
    counter = 0
    overall_steps = 0
    overall_time = 0

    t_1 = time()

    while not success and counter < 20:
        success, T, steps = improvedRRT(c_init, c_goal, impr_steps, N_extend, e) # n^2
        P_best = []
        T_node = T[0][-1]

        while T_node.parent is not None:
            P_best.append(T_node)
            T_node = T_node.parent

        P_best.reverse()

        counter += 1
        overall_steps += steps

        for c_cur in P_best[1:]:
            ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
            ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)
            ax.plot(c_cur.parent.coords[0], c_cur.parent.coords[1], 'ko', markersize=3, zorder=5, alpha=0.1)
            ax.plot(c_cur.coords[0], c_cur.coords[1], 'ko', markersize=3, zorder=5, alpha=0.1)
            ax.plot([c_cur.coords[0], c_cur.parent.coords[0]],
                    [c_cur.coords[1], c_cur.parent.coords[1]], 'k', markersize=3, zorder=1, alpha=0.1)

        plt.pause(0.25)

    t_2 = time()

    overall_time += t_2 - t_1

    if not success:
        return False, T, overall_steps, overall_time

    for _ in range(N_steps):
        t_3 = time()
        success, T, steps = improvedRRT(c_init, c_goal, impr_steps, N_extend, e) # n^2
        overall_steps += steps
        P_new = []
        T_node = T[0][-1]

        while T_node.parent is not None:
            P_new.append(T_node)
            T_node = T_node.parent

        P_new.reverse()

        t_4 = time()

        overall_time += t_4 - t_3

        for l in ax.lines[:]:
            l.remove()
        for t in ax.texts[:]:
            t.remove()

        for c_cur in P_new[1:]:
            ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
            ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)
            ax.plot(c_cur.parent.coords[0], c_cur.parent.coords[1], 'ko', markersize=3, zorder=5, alpha=0.1)
            ax.plot(c_cur.coords[0], c_cur.coords[1], 'ko', markersize=3, zorder=5, alpha=0.1)
            ax.plot([c_cur.coords[0], c_cur.parent.coords[0]],
                    [c_cur.coords[1], c_cur.parent.coords[1]], 'k', markersize=3, zorder=1, alpha=0.1)

        overall_distance = 0

        cur_node = P_new[-1]

        while cur_node.parent is not None:
            overall_distance += np.linalg.norm(cur_node.coords - cur_node.parent.coords)

            cur_node = cur_node.parent

        #print(overall_distance)

        # for c_cur in P_best[1:]:
        #     ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
        #     ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)
        #     ax.plot(c_cur.parent.coords[0], c_cur.parent.coords[1], 'ko', markersize=3, zorder=5)
        #     ax.plot(c_cur.coords[0], c_cur.coords[1], 'ko', markersize=3, zorder=5)
        #     ax.plot([c_cur.coords[0], c_cur.parent.coords[0]],
        #             [c_cur.coords[1], c_cur.parent.coords[1]], 'b', markersize=3, zorder=1)

        if success:
            t_5 = time()

            P_best, intersections = pathFusion(P_best, P_new, fusion_border=1.5) # n^2

            P_best = pathFineTuning(P_best, e) # n

            t_6 = time()

            overall_time += t_6 - t_5

            #print(t_4 - t_3, t_6 - t_5)

            for c_cur, c_prev in intersections:
                ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
                ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)
                ax.plot(c_prev.coords[0], c_prev.coords[1], 'yo', markersize=5, zorder=5)
                ax.plot(c_cur.coords[0], c_cur.coords[1], 'yo', markersize=5, zorder=5)

        for c_cur in range(len(P_best) - 1):
            c_prev = P_best[c_cur + 1]
            c_cur = P_best[c_cur]

            # if c_prev.parent != c_cur:
            #     print(c_prev.coords)

            ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
            ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)
            ax.plot(c_prev.coords[0], c_prev.coords[1], 'ko', markersize=3, zorder=5)
            ax.plot(c_cur.coords[0], c_cur.coords[1], 'ko', markersize=3, zorder=5)
            ax.plot([c_cur.coords[0], c_prev.coords[0]],
                    [c_cur.coords[1], c_prev.coords[1]], 'b', markersize=3, zorder=1)

        plt.pause(0.25)

    T[0] = P_best

    return True, T, overall_steps, overall_time

c_init = Node((0.0, 0.0))
c_goal = Node((95.0, 95.0))



from maps import maps

selected_map = maps[3]
for selected_map in maps:
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_xlim(MAP_BOUNDS[0], MAP_BOUNDS[1])
    ax.set_ylim(MAP_BOUNDS[2], MAP_BOUNDS[3])
    OBSTACLES = selected_map

    for obstacle in selected_map:
        ax.add_patch(obstacle)


    ax.plot(c_goal.coords[0], c_goal.coords[1], 'ro', markersize=10, zorder=5)
    ax.plot(c_init.coords[0], c_init.coords[1], 'ro', markersize=10, zorder=5)

    success, T, steps, times = RRT(c_init, c_goal, N_steps=50, impr_steps=5000, N_extend=50, e=5)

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

            #print(cur_node.coords, cur_node.parent.coords)

            cur_node = cur_node.parent
            plt.pause(0.05)

    print('Длина пути: ', overall_distance)
    print('Шагов сделано: ', steps)
    print("Время: ", times)

    plt.show()

