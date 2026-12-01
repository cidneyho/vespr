"""Turn a left IR frame into the branch model's input, and its output into branch masks.

NumPy and OpenCV only, because the Jetson has no torch or ultralytics. It does what Ultralytics
does around the network when a run is exported and scored (letterboxing, non-maximum suppression,
mask assembly), and test_yolo_seg.py checks it against Ultralytics.

The network itself is behind a runner: an object whose run(blob) takes the 1 x 3 x size x size
input and returns the two outputs (boxes, prototypes). See runners.py.
"""

from dataclasses import dataclass
from typing import NamedTuple

import cv2
import numpy as np

PAD_VALUE = 114  # the gray Ultralytics pads letterboxed images with
CONFIDENCE = 0.25  # Ultralytics' own defaults
NMS_IOU = 0.7
MAX_DETECTIONS = 10


class Letterbox(NamedTuple):
    """How a frame was fitted into the square input."""

    scale: float  # input pixels per frame pixel
    left: int  # padding left of the frame, in input pixels
    top: int
    width: int  # the scaled frame's size inside the square
    height: int


@dataclass(frozen=True)
class Detection:
    """One branch found in a frame."""

    confidence: float
    box: tuple[float, float, float, float]  # x1, y1, x2, y2 in frame pixels
    mask: np.ndarray  # H x W bool, the frame's own size


def letterbox(shape, size):
    """Return the Letterbox that fits a frame of this (height, width) into a size x size square."""
    height, width = shape
    scale = min(size / height, size / width)
    new_width, new_height = round(width * scale), round(height * scale)
    # The 0.1 is Ultralytics' way of putting an odd pixel of padding on the right and bottom.
    left = round((size - new_width) / 2 - 0.1)
    top = round((size - new_height) / 2 - 0.1)
    return Letterbox(scale, left, top, new_width, new_height)


def preprocess(image, size):
    """Return (blob, box) for an H x W uint8 frame: the network's input and its Letterbox.

    The frame is scaled to fit the square, padded gray and copied into three identical channels,
    as in training. It is resized once, before the copy. blob is 1 x 3 x size x size float32,
    0 to 1.
    """
    box = letterbox(image.shape, size)
    if (box.width, box.height) != (image.shape[1], image.shape[0]):
        image = cv2.resize(image, (box.width, box.height), interpolation=cv2.INTER_LINEAR)
    square = np.full((size, size), PAD_VALUE, dtype=np.uint8)
    square[box.top:box.top + box.height, box.left:box.left + box.width] = image
    channel = square.astype(np.float32) / 255
    # Copied, not broadcast: the GPU upload needs one contiguous block.
    return np.repeat(channel[None, None], 3, axis=1), box


def _corners(boxes):
    """Return center x, center y, width, height boxes as x1, y1, x2, y2."""
    half = boxes[:, 2:4] / 2
    return np.concatenate([boxes[:, :2] - half, boxes[:, :2] + half], axis=1)


def non_max_suppression(corners, scores, max_iou=NMS_IOU, limit=MAX_DETECTIONS):
    """Return the indexes to keep, best score first: each overlaps no better one above max_iou."""
    areas = np.prod(np.clip(corners[:, 2:] - corners[:, :2], 0, None), axis=1)
    order = np.argsort(-scores, kind='stable')
    keep = []
    while len(order) and len(keep) < limit:
        best, order = order[0], order[1:]
        keep.append(int(best))
        low = np.maximum(corners[best, :2], corners[order, :2])
        high = np.minimum(corners[best, 2:], corners[order, 2:])
        overlap = np.prod(np.clip(high - low, 0, None), axis=1)
        iou = overlap / np.maximum(areas[best] + areas[order] - overlap, 1e-9)
        order = order[iou <= max_iou]
    return keep


def postprocess(boxes, prototypes, box, shape, confidence=CONFIDENCE):
    """Return the Detections, most confident first, from the network's two outputs.

    boxes is 1 x 37 x N: center x, center y, width, height (input pixels), the branch score and 32
    mask coefficients per candidate. prototypes is 1 x 32 x size/4 x size/4: a mask is their sum
    weighted by its coefficients, branch where positive. box is the frame's Letterbox and shape
    its (height, width).
    """
    candidates = np.asarray(boxes, dtype=np.float32)[0].T
    candidates = candidates[candidates[:, 4] > confidence]
    if not len(candidates):
        return []
    corners = _corners(candidates[:, :4])
    keep = non_max_suppression(corners, candidates[:, 4])

    prototypes = np.asarray(prototypes, dtype=np.float32)[0]
    channels, proto_height, proto_width = prototypes.shape
    weights = candidates[keep, 5:5 + channels]
    logits = (weights @ prototypes.reshape(channels, -1)).reshape(-1, proto_height, proto_width)

    height, width = shape
    detections = []
    for index, logit in zip(keep, logits, strict=True):
        x1, y1, x2, y2 = (corners[index] - (box.left, box.top) * 2) / box.scale
        x1, x2 = np.clip((x1, x2), 0, width)
        y1, y2 = np.clip((y1, y2), 0, height)
        # Back to the input square, cut the padding off, then to the frame's own size. The
        # logits are resized, not a mask of them, so the edge lands between prototype cells.
        full = cv2.resize(logit, (proto_width * 4, proto_height * 4),
                          interpolation=cv2.INTER_LINEAR)
        full = full[box.top:box.top + box.height, box.left:box.left + box.width]
        full = cv2.resize(full, (width, height), interpolation=cv2.INTER_LINEAR)
        mask = np.zeros((height, width), dtype=bool)
        # A pixel is inside the box when its index is at least x1 and less than x2, as in
        # Ultralytics' crop_mask.
        rows = slice(int(np.ceil(y1)), int(np.ceil(y2)))
        columns = slice(int(np.ceil(x1)), int(np.ceil(x2)))
        mask[rows, columns] = full[rows, columns] > 0
        detections.append(Detection(float(candidates[index, 4]),
                                    (float(x1), float(y1), float(x2), float(y2)), mask))
    return detections


def merged_mask(detections, shape):
    """Return every detection's pixels as one boolean mask of this (height, width)."""
    mask = np.zeros(shape, dtype=bool)
    for detection in detections:
        mask |= detection.mask
    return mask


def detect(runner, image, confidence=CONFIDENCE):
    """Return the Detections a runner finds in an H x W uint8 frame."""
    blob, box = preprocess(image, runner.size)
    boxes, prototypes = runner.run(blob)
    return postprocess(boxes, prototypes, box, image.shape, confidence)
