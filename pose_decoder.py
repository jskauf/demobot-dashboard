"""Decode one Hailo YOLOv8s-pose frame from dequantized FLOAT32 output streams.

Rows are [x0,y0,x1,y1,score,[[x,y,confidence], ...]] in original-image
fractions. COCO joints 15 and 16 are the left and right ankles. Joints in
letterbox padding or beyond the picture are returned with zero confidence.
"""
import numpy as np

_SIZE = 640
_BINS = np.arange(16, dtype=np.float32)


def _heads(outputs):
    """Group by shape because HailoRT stream order varies with the runtime."""
    heads = {}
    for value in outputs.values():
        a = np.asarray(value)
        if a.ndim == 4 and a.shape[0] == 1:
            a = a[0]
        if a.ndim != 3 or a.shape[0] != a.shape[1] or not np.issubdtype(a.dtype, np.floating):
            raise ValueError('Expected one dequantized NHWC pose frame')
        heads[a.shape[0], a.shape[2]] = a
    if len(outputs) != 9 or set(heads) != {(n, c) for n in (20, 40, 80) for c in (64, 1, 51)}:
        raise ValueError('Expected YOLOv8s-pose 640 output heads')
    return heads


def pose_people(outputs, w, h, left, top, threshold=.5, iou=.5, limit=12):
    """Convert pipe.infer's output dict using the resized image and pad offsets."""
    if w <= 0 or h <= 0 or min(left, top) < 0 or left + w > _SIZE or top + h > _SIZE:
        raise ValueError('Invalid letterbox dimensions')
    heads = _heads(outputs)
    candidates = []
    for n in (20, 40, 80):
        # The HEF already applies sigmoid to person scores, but not joint scores.
        scores = heads[n, 1][:, :, 0]
        y, x = np.nonzero((scores >= threshold) & (scores <= 1.00001))
        if not len(x):
            continue
        stride = _SIZE // n
        cell = np.column_stack((x, y)).astype(np.float32)
        logits = heads[n, 64][y, x].reshape(-1, 4, 16)
        # Distribution focal loss predicts four distances from each cell center.
        with np.errstate(invalid='ignore', over='ignore'):
            weights = np.exp(logits - logits.max(axis=-1, keepdims=True))
            distances = (weights * _BINS).sum(axis=-1) / weights.sum(axis=-1)
        boxes = np.hstack((cell + .5 - distances[:, :2], cell + .5 + distances[:, 2:])) * stride
        boxes[:, 0::2] = (boxes[:, 0::2] - left) / w
        boxes[:, 1::2] = (boxes[:, 1::2] - top) / h
        for index, (row, col) in enumerate(zip(y, x)):
            candidates.append((float(scores[row, col]), boxes[index], n, row, col))

    kept = []
    for score, box, n, row, col in sorted(candidates, key=lambda item: -item[0]):
        if len(kept) >= limit:
            break
        if not np.isfinite(box).all():
            continue
        x0, y0, x1, y1 = (round(float(v), 4) for v in box.clip(0, 1))
        area = (x1 - x0) * (y1 - y0)
        if area <= 0:
            continue
        for a, b, c, d, *_ in kept:
            intersection = max(0, min(x1, c) - max(x0, a)) * max(0, min(y1, d) - max(y0, b))
            if intersection > iou * (area + (c - a) * (d - b) - intersection):
                break
        else:
            joints = heads[n, 51][row, col].reshape(17, 3).astype(np.float64)
            valid = np.isfinite(joints).all(axis=1)
            joints[~valid] = 0
            joints[:, 0] = ((2 * joints[:, 0] + col) * (_SIZE // n) - left) / w
            joints[:, 1] = ((2 * joints[:, 1] + row) * (_SIZE // n) - top) / h
            valid &= ((joints[:, :2] >= 0) & (joints[:, :2] <= 1)).all(axis=1)
            joints[:, 2] = np.where(valid, 1 / (1 + np.exp(-joints[:, 2].clip(-80, 80))), 0)
            kept.append([x0, y0, x1, y1, round(min(1., score), 4),
                         joints.clip(0, 1).round(4).tolist()])
    return kept
