"""Tests for inference/time_engine.py and training/pack_for_jetson.py."""

import json

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from tiny_dataset import make_tiny_dataset  # noqa: E402

from perch_perception.inference import time_engine  # noqa: E402
from perch_perception.inference.runners import RunnerError  # noqa: E402
from perch_perception.inference.time_engine import (  # noqa: E402
    Pack, check_engine, compare_masks, failures, load_pack, main, summarize, temperatures,
    time_frames)
from perch_perception.training.dataset import DatasetError, LeakageError  # noqa: E402
from perch_perception.training.pack_for_jetson import pack_run  # noqa: E402

# Expected from Ultralytics' export of the tiny run; see test_export_model.py.
pytestmark = [
    pytest.mark.filterwarnings('ignore:You are using the legacy TorchScript-based ONNX export'),
    pytest.mark.filterwarnings('ignore:The feature will be removed'),
    pytest.mark.filterwarnings('ignore:Converting a tensor to a Python boolean'),
]


class Clock:
    """A clock that only moves when told to, with a matching sleep."""

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        self.now += 1e-6  # so a loop waiting for a time ends
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Runner:
    """Takes a set time per frame on a Clock, and finds nothing or a branch over the middle."""

    size = 64

    def __init__(self, clock=None, seconds=0.0, finds=False):
        self.clock, self.seconds, self.finds = clock, seconds, finds
        self.starts = []

    def run(self, blob):
        if self.clock:
            self.starts.append(self.clock.now)
            self.clock.sleep(self.seconds)
        boxes = np.zeros((1, 37, 2), dtype=np.float32)
        prototypes = np.ones((1, 32, 16, 16), dtype=np.float32)
        if self.finds:
            boxes[0, :6, 0] = (32, 32, 20, 10, 0.9, 1.0)
        return boxes, prototypes


IMAGES = [np.zeros((64, 64), dtype=np.uint8)]


def test_paced_frames_start_a_period_apart(monkeypatch):
    monkeypatch.setattr(time_engine, 'WARMUP_FRAMES', 0)
    clock = Clock()
    runner = Runner(clock, 0.010)

    rows = time_frames(runner, IMAGES, 1.0, fps=10, clock=clock, sleep=clock.sleep)

    assert len(rows) in (10, 11)  # the last is due right as the time is up
    assert np.diff(runner.starts) == pytest.approx(0.1, abs=1e-3)
    assert rows[:, 1] == pytest.approx(0.010, abs=1e-4)
    assert rows[:, 3] == pytest.approx(rows[:, :3].sum(axis=1), abs=1e-6)


def test_frames_slower_than_the_period_are_not_caught_up_on(monkeypatch):
    monkeypatch.setattr(time_engine, 'WARMUP_FRAMES', 0)
    clock = Clock()

    rows = time_frames(Runner(clock, 0.15), IMAGES, 1.5, fps=10, clock=clock, sleep=clock.sleep)

    assert summarize(rows, 0.1)['late'] == 1.0
    assert len(rows) <= 10


def test_warmup_frames_are_not_counted(monkeypatch):
    monkeypatch.setattr(time_engine, 'WARMUP_FRAMES', 5)
    clock = Clock()
    runner = Runner(clock, 0.1)

    rows = time_frames(runner, IMAGES, 1.0, clock=clock, sleep=clock.sleep)

    assert len(runner.starts) == len(rows) + 5


def test_a_summary_has_every_stage_and_shows_a_slowdown():
    total = np.array([0.010] * 50 + [0.030] * 50)
    rows = np.stack([total * 0.1, total * 0.8, total * 0.1, total], axis=1)

    summary = summarize(rows, period=0.02)

    assert summary['network']['p50'] == pytest.approx(16, abs=8.1)
    assert summary['total']['max'] == pytest.approx(30)
    assert summary['start_p95'] == pytest.approx(10)
    assert summary['end_p95'] == pytest.approx(30)
    assert summary['late'] == 0.5


GOOD_MASKS = {'median_iou': 0.99, 'min_iou': 0.9, 'found_by_one': []}


@pytest.mark.parametrize('p95, late, masks, reason', [
    (20, 0.0, GOOD_MASKS, None),
    (40, 0.0, GOOD_MASKS, 'over the 33 ms budget'),
    (20, 0.02, GOOD_MASKS, 'longer than one frame'),
    (20, 0.0, {**GOOD_MASKS, 'median_iou': 0.9}, 'median mask IoU'),
    (20, 0.0, {**GOOD_MASKS, 'median_iou': None}, 'median mask IoU'),
    (20, 0.0, {**GOOD_MASKS, 'found_by_one': ['a.png']}, 'only one of'),
])
def test_each_thing_that_can_fail_gives_its_reason(p95, late, masks, reason):
    found = failures({'total': {'p95': p95}, 'late': late}, masks, 15, 33)

    assert len(found) == (reason is not None)
    assert reason is None or reason in found[0]


def test_masks_found_by_only_one_are_listed():
    empty = np.zeros((64, 64), dtype=bool)
    pack = Pack(['a.png'], IMAGES, [empty])

    result = compare_masks(Runner(finds=True), pack)

    assert result == {'median_iou': None, 'min_iou': None, 'found_by_one': ['a.png']}


def test_temperatures_skip_a_zone_that_cannot_be_read(tmp_path):
    for name, temp in (('0', '45500'), ('1', 'broken')):
        zone = tmp_path / f'thermal_zone{name}'
        zone.mkdir()
        (zone / 'type').write_text(f'zone{name}\n')
        (zone / 'temp').write_text(temp)

    assert temperatures(tmp_path) == {'zone0': 45.5}


@pytest.fixture
def exported(tiny_run):
    """Return (dataset, run name) of the tiny run, exported to ONNX."""
    pytest.importorskip('onnxruntime')
    from perch_perception.training.export_model import export_run
    from perch_perception.training.train import load_config

    dataset, run_dir = tiny_run
    export_run(dataset, run_dir.name, load_config())
    return dataset, run_dir.name


def test_a_pack_has_the_model_and_val_frames_with_their_masks(exported):
    dataset, run = exported

    pack = pack_run(dataset, run, count=4)

    assert (pack / 'model.onnx').exists()
    info = json.loads((pack / 'pack.json').read_text())
    assert info['image_size'] == 64
    names = [frame['name'] for frame in info['frames']]
    assert len(names) == 4
    assert all(name.startswith(('indoor_b', 'outdoor_b')) for name in names)  # val clips only
    loaded = load_pack(pack)
    assert loaded.names == names
    assert loaded.masks[0].shape == loaded.images[0].shape == (96, 96)


def test_timing_a_pack_on_the_onnx_backend_saves_the_result(exported, monkeypatch, capsys):
    monkeypatch.setattr(time_engine, 'WARMUP_FRAMES', 1)
    dataset, run = exported
    pack = pack_run(dataset, run, count=4)

    # The barely trained model finds nothing, so no mask can be compared and the check fails.
    status = main([str(pack), '--backend', 'onnx', '--seconds', '0.3', '--fps', '20'])

    [saved] = pack.glob('timing_onnx_*.json')
    result = json.loads(saved.read_text())
    assert result['size'] == 64
    assert result['paced']['frames'] >= 3
    assert result['masks']['found_by_one'] == []
    assert status == (0 if result['passed'] else 1)
    assert 'flat out' in capsys.readouterr().out


def test_packing_a_run_that_is_not_exported_is_an_error(tmp_path):
    dataset = make_tiny_dataset(tmp_path / 'dataset')
    weights = dataset.runs_dir / 'r1' / 'weights'
    weights.mkdir(parents=True)
    (weights / 'best.pt').write_bytes(b'')
    (weights.parent / 'run.json').write_text(
        json.dumps({'image_size': 64, 'clips': {'train': [], 'val': []}}))

    with pytest.raises(DatasetError, match='run export_model'):
        pack_run(dataset, 'r1')


def test_packing_refuses_when_a_held_clip_was_used(tmp_path):
    dataset = make_tiny_dataset(tmp_path / 'dataset')
    (dataset.runs_dir / 'r1').mkdir(parents=True)
    (dataset.runs_dir / 'r1' / 'run.json').write_text(
        json.dumps({'clips': {'train': ['outdoor_c'], 'val': []}}))

    with pytest.raises(LeakageError, match='outdoor_c'):
        pack_run(dataset, 'r1')


def write_engine(folder, onnx_md5):
    (folder / 'pack.json').write_text(json.dumps({'onnx_md5': 'new', 'frames': []}))
    (folder / 'model_fp16.engine').write_bytes(b'engine')
    (folder / 'model_fp16.json').write_text(json.dumps({'onnx_md5': onnx_md5}))


def test_an_engine_of_this_packs_model_is_accepted(tmp_path):
    write_engine(tmp_path, 'new')

    assert check_engine(tmp_path, 'fp16') == tmp_path / 'model_fp16.engine'


def test_an_engine_of_an_older_model_is_refused(tmp_path):
    write_engine(tmp_path, 'old')

    with pytest.raises(RunnerError, match='build it again'):
        check_engine(tmp_path, 'fp16')


def test_timing_before_building_says_to_build(tmp_path, capsys):
    (tmp_path / 'pack.json').write_text(json.dumps({'onnx_md5': 'new', 'frames': []}))

    with pytest.raises(RunnerError, match='run build_engine first'):
        check_engine(tmp_path, 'fp16')


def test_a_folder_that_is_not_a_pack_is_an_error(tmp_path, capsys):
    assert main([str(tmp_path)]) == 1
    assert 'not a pack' in capsys.readouterr().err
