"""Tests for inference/yolo_seg.py: a frame into the network's input, its output into masks."""

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from perch_perception.inference.yolo_seg import (  # noqa: E402
    PAD_VALUE, detect, letterbox, merged_mask, non_max_suppression, postprocess, preprocess)

# Expected from Ultralytics' export of the tiny run; see test_export_model.py.
pytestmark = [
    pytest.mark.filterwarnings('ignore:You are using the legacy TorchScript-based ONNX export'),
    pytest.mark.filterwarnings('ignore:The feature will be removed'),
    pytest.mark.filterwarnings('ignore:Converting a tensor to a Python boolean'),
]


def test_a_wide_frame_is_padded_above_and_below():
    box = letterbox((480, 848), 640)

    assert (box.width, box.height) == (640, 362)
    assert (box.left, box.top) == (0, 139)
    assert box.scale == pytest.approx(640 / 848)


def test_an_odd_pixel_of_padding_goes_to_the_bottom():
    box = letterbox((480, 848), 416)  # 416 - 235 = 181 pixels of padding

    assert box.height == 235
    assert box.top == 90


def test_the_input_is_three_identical_channels_from_0_to_1_padded_gray():
    blob, box = preprocess(np.full((48, 96), 255, dtype=np.uint8), 96)

    assert blob.shape == (1, 3, 96, 96)
    assert blob.dtype == np.float32
    assert blob.flags['C_CONTIGUOUS']
    assert (blob[0, 0] == blob[0, 1]).all() and (blob[0, 0] == blob[0, 2]).all()
    assert blob[0, 0, 48, 48] == 1.0
    assert blob[0, 0, 0, 0] == pytest.approx(PAD_VALUE / 255)


def test_nms_drops_an_overlapping_box_and_keeps_a_separate_one():
    corners = np.array([[0, 0, 10, 10], [0, 0, 10, 9], [50, 50, 60, 60]], dtype=float)

    assert non_max_suppression(corners, np.array([0.5, 0.9, 0.3])) == [1, 2]


def test_nms_keeps_at_most_the_limit():
    corners = np.array([[i * 20, 0, i * 20 + 10, 10] for i in range(5)], dtype=float)

    assert non_max_suppression(corners, np.linspace(0.9, 0.5, 5), limit=2) == [0, 1]


def outputs(rows, size=64):
    """Return the network's outputs: candidates (cx, cy, w, h, score) and prototypes.

    The first prototype is 1 everywhere and every candidate uses only it, so a mask fills its box.
    """
    boxes = np.zeros((1, 37, len(rows) + 1), dtype=np.float32)  # and one empty candidate
    for index, row in enumerate(rows):
        boxes[0, :5, index] = row
        boxes[0, 5, index] = 1.0
    prototypes = np.zeros((1, 32, size // 4, size // 4), dtype=np.float32)
    prototypes[0, 0] = 1.0
    return boxes, prototypes


def test_a_box_comes_back_in_frame_pixels_with_its_mask_inside_it():
    shape = (64, 128)  # halved into a 64 square, with 16 pixels of padding above and below
    box = letterbox(shape, 64)

    [found] = postprocess(*outputs([(32, 32, 16, 8, 0.8)]), box, shape)

    assert found.confidence == pytest.approx(0.8)
    assert found.box == pytest.approx((48, 24, 80, 40))
    expected = np.zeros(shape, dtype=bool)
    expected[24:40, 48:80] = True
    assert (found.mask == expected).all()


def test_a_box_over_the_frames_edge_is_cut_to_the_frame():
    [found] = postprocess(*outputs([(0, 32, 20, 8, 0.8)]), letterbox((64, 64), 64), (64, 64))

    assert found.box[0] == 0
    assert found.mask[:, 0].any()


def test_detections_come_most_confident_first_and_weak_ones_are_dropped():
    found = postprocess(
        *outputs([(10, 10, 8, 8, 0.4), (50, 50, 8, 8, 0.9), (30, 30, 8, 8, 0.2)]),
        letterbox((64, 64), 64), (64, 64))

    assert [round(d.confidence, 1) for d in found] == [0.9, 0.4]


def test_nothing_found_is_an_empty_mask():
    found = postprocess(*outputs([]), letterbox((64, 64), 64), (64, 64))

    assert found == []
    assert not merged_mask(found, (64, 64)).any()


def test_detections_match_ultralytics(tiny_run):
    # The barely trained model needs a very low confidence to find anything. The test is that
    # both find the same boxes and nearly the same pixels.
    pytest.importorskip('onnxruntime')
    from ultralytics import YOLO

    from perch_perception.inference.runners import OnnxRunner
    from perch_perception.training.dataset import labeled_frames
    from perch_perception.training.export_model import export_run
    from perch_perception.training.train import load_config

    dataset, run_dir = tiny_run
    onnx = export_run(dataset, run_dir.name, load_config())
    model, runner = YOLO(str(onnx), task='segment'), OnnxRunner(onnx)
    compared = 0
    for row in labeled_frames(dataset, 'val'):
        path = dataset.image_path(row.frame_id)
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        ours = detect(runner, image, confidence=0.005)
        theirs = model.predict(str(path), imgsz=64, conf=0.005, device='cpu', max_det=10,
                               rect=False, retina_masks=True, verbose=False)[0]

        assert len(ours) == len(theirs.boxes)
        for mine, confidence, corners, mask in zip(
                ours, theirs.boxes.conf.tolist(), theirs.boxes.xyxy.tolist(),
                theirs.masks.data.numpy() > 0 if len(ours) else [], strict=True):
            assert mine.confidence == pytest.approx(confidence, abs=1e-3)
            assert mine.box == pytest.approx(corners, abs=0.1)
            union = (mine.mask | mask).sum()
            # A few pixels either way are rounding in how each resizes the mask.
            assert (mine.mask ^ mask).sum() <= max(10, 0.1 * union)
            compared += 1
    assert compared > 0
