"""Narrow NumPy import boundary for the derived Ultralytics tracker."""
import logging
import numpy as np
from .upstream_math import bbox_ioa, _linear_sum_assignment_numpy

LOGGER = logging.getLogger('nano_botsort')


def xywh2ltwh(box):
    result = np.copy(box)
    result[..., :2] -= result[..., 2:4]/2
    return result


def build_encoder(with_reid, model, device=None):
    if with_reid:
        raise ValueError('ReID is not part of the legacy Nano deployment')
    return None


def smooth_feature(*args):
    raise ValueError('ReID is disabled')


def batch_probiou(*args):
    raise ValueError('Oriented boxes are not part of this deployment')


def linear_assignment(cost_matrix, thresh, use_lap=True):
    """Solve the same cost-limited assignment objective as lapjv cost_limit.

    Dummy matches cost half the threshold on either side. A real pair only wins
    over leaving both unmatched if its cost is below the threshold. Exact-cost
    ties may choose a different equivalent optimal assignment.
    """
    costs = np.asarray(cost_matrix, dtype=np.float64)
    rows, cols = costs.shape
    if not rows or not cols:
        return np.empty((0,2),dtype=int), tuple(range(rows)), tuple(range(cols))
    if not np.isfinite(costs).all():
        raise ValueError('Association costs must be finite')
    padded = np.full((rows+cols,rows+cols),float(thresh)/2)
    padded[:rows,:cols] = costs
    padded[rows:,cols:] = 0
    r,c = _linear_sum_assignment_numpy(padded)
    pairs = [(int(a),int(b)) for a,b in zip(r,c) if a < rows and b < cols and costs[a,b] <= thresh]
    matches = np.asarray(pairs,dtype=int).reshape(-1,2)
    used_r,used_c = set(matches[:,0]),set(matches[:,1])
    return matches, tuple(i for i in range(rows) if i not in used_r), tuple(i for i in range(cols) if i not in used_c)
