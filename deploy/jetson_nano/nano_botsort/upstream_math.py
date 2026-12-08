import numpy as np
# Derived from Ultralytics 8.4.102, AGPL-3.0. See LICENSE and upstream.json.
def _linear_sum_assignment_numpy(a):
    n, m = a.shape
    if n == 0 or m == 0:
        return (np.empty(0, dtype=np.intp), np.empty(0, dtype=np.intp))
    transposed = n > m
    if transposed:
        a, n, m = (a.T, m, n)
    u, v = (np.zeros(n + 1), np.zeros(m + 1))
    p, way = (np.zeros(m + 1, np.intp), np.zeros(m + 1, np.intp))
    for i in range(1, n + 1):
        p[0], j0 = (i, 0)
        minv, used = (np.full(m + 1, np.inf), np.zeros(m + 1, bool))
        while True:
            used[j0] = True
            i0 = p[j0]
            cur = a[i0 - 1] - u[i0] - v[1:]
            improve = ~used[1:] & (cur < minv[1:])
            minv[1:][improve], way[1:][improve] = (cur[improve], j0)
            j1 = int(np.argmin(np.where(used[1:], np.inf, minv[1:]))) + 1
            delta = minv[j1]
            u[p[used]] += delta
            v[used] -= delta
            minv[~used] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while j0:
            p[j0] = p[way[j0]]
            j0 = way[j0]
    cols = np.nonzero(p[1:])[0]
    rows = p[1:][cols] - 1
    row_ind, col_ind = (cols, rows) if transposed else (rows, cols)
    order = np.argsort(row_ind, kind='mergesort')
    return (row_ind[order].astype(np.intp), col_ind[order].astype(np.intp))

# Derived from Ultralytics 8.4.102, AGPL-3.0. See LICENSE and upstream.json.
def bbox_ioa(box1, box2, iou=False, eps=1e-07):
    b1_x1, b1_y1, b1_x2, b1_y2 = box1.T
    b2_x1, b2_y1, b2_x2, b2_y2 = box2.T
    inter_area = (np.minimum(b1_x2[:, None], b2_x2) - np.maximum(b1_x1[:, None], b2_x1)).clip(0) * (np.minimum(b1_y2[:, None], b2_y2) - np.maximum(b1_y1[:, None], b2_y1)).clip(0)
    area = (b2_x2 - b2_x1) * (b2_y2 - b2_y1)
    if iou:
        box1_area = (b1_x2 - b1_x1) * (b1_y2 - b1_y1)
        area = area + box1_area[:, None] - inter_area
    return inter_area / (area + eps)
