"""平面栅格的几何净空与四邻域 A*，只返回格子索引。"""

import heapq

import numpy as np
from scipy.ndimage import distance_transform_edt

STEP = 50  # 毫米。栅格原点在左下，数组下标为 (行 y, 列 x)。


def clearance(ground):
    """半格网格保留矩形边界和角点，计算中心到最近禁行格的距离，单位 mm。"""
    h, w = ground.shape
    fine = np.zeros((2 * h + 1, 2 * w + 1), dtype=bool)
    fine[1::2, 1::2] = ground
    fine[1::2, 2:-1:2] = ground[:, :-1] & ground[:, 1:]
    fine[2:-1:2, :] = fine[1:-2:2, :] & fine[3::2, :]
    return distance_transform_edt(fine, sampling=STEP / 2)[1::2, 1::2]


def astar(distance, radius, start, goal):
    """先比较路径长度，再优先最大化整条路上最小的中心净空。"""
    h, w = distance.shape

    def valid(p):
        return 0 <= p[0] < h and 0 <= p[1] < w and distance[p] >= radius

    if not valid(start) or not valid(goal):
        return []
    todo = [(0, -distance[start], 0, start)]
    prev, cost = {start: None}, {start: (0, -distance[start])}
    while todo:
        _, neg_clear, g, p = heapq.heappop(todo)
        if (g, neg_clear) != cost[p]:
            continue
        if p == goal:
            path = []
            while p is not None:
                path.append(p)
                p = prev[p]
            return path[::-1]
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            q = p[0] + dr, p[1] + dc
            if not valid(q):
                continue
            score = g + 1, max(neg_clear, -distance[q])
            if q not in cost or score < cost[q]:
                cost[q], prev[q] = score, p
                d = abs(q[0] - goal[0]) + abs(q[1] - goal[1])
                heapq.heappush(todo, (g + 1 + d, score[1], g + 1, q))
    return []
