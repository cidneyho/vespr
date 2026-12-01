"""Time the whole branch detector on real frames, and check its masks. Run it on the Jetson.

    python3 -m perch_perception.inference.time_engine ~/vespr_engines/2026-12-01_640_01

Each frame is timed from grayscale image to masks: fitting it to the input, the GPU upload, the
network, the download, and building the masks. Two runs, --seconds each:

- flat out: one frame after another, the most the detector can do
- paced: one frame every 1/--fps seconds, as in flight. The Jetson slows its clocks between
  frames, so a frame can take longer paced than flat out. This run decides.

It passes when, paced, 95% of frames take at most --budget-ms (the 95th percentile),
no more than 1% of frames take longer than 1/--fps, and the masks agree with the ONNX file's.
The result, with the Jetson's power mode and temperatures, goes in the pack as
timing_<precision>_<time>.json.

--backend onnx runs the ONNX file on the CPU instead, to try this script without a Jetson.
"""

import argparse
import json
import math
import platform
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import NamedTuple

import cv2
import numpy as np

from perch_perception.inference.build_engine import PRECISIONS, engine_path
from perch_perception.inference.runners import OnnxRunner, RunnerError, TensorRtRunner
from perch_perception.inference.yolo_seg import detect, merged_mask, postprocess, preprocess

FPS = 15.0  # why 15: see README.md in this folder
BUDGET_MS = 33.0  # half of a 15 fps frame; the rest is for depth, the pose and everything else
MAX_LATE = 0.01
MIN_MEDIAN_IOU = 0.95
WARMUP_FRAMES = 50
SPIN = 0.002  # s before a paced frame is due to stop sleeping and wait in a loop
STAGES = ('preprocess', 'network', 'postprocess', 'total')


class Pack(NamedTuple):
    """The frames of a pack, with the mask the ONNX file gave for each."""

    names: list[str]
    images: list[np.ndarray]
    masks: list[np.ndarray]


def load_pack(folder):
    """Read a folder written by training/pack_for_jetson.py."""
    folder = Path(folder)
    try:
        info = json.loads((folder / 'pack.json').read_text())
        names = [frame['name'] for frame in info['frames']]
    except (OSError, ValueError, KeyError) as error:
        raise RunnerError(f'{folder} is not a pack from pack_for_jetson: {error!r}') from None
    images = [cv2.imread(str(folder / 'frames' / name), cv2.IMREAD_GRAYSCALE) for name in names]
    masks = [cv2.imread(str(folder / 'masks' / name), cv2.IMREAD_GRAYSCALE) for name in names]
    missing = [name for name, image, mask in zip(names, images, masks, strict=True)
               if image is None or mask is None]
    if missing or not names:
        raise RunnerError(f'{folder} has no frames, or some cannot be read: {missing}')
    return Pack(names, images, [mask > 0 for mask in masks])


def check_engine(folder, precision):
    """Return the path of a pack's engine, checking it was built from the pack's ONNX file."""
    path = engine_path(folder, precision)
    try:
        built_from = json.loads(path.with_suffix('.json').read_text())['onnx_md5']
        packed = json.loads((Path(folder) / 'pack.json').read_text())['onnx_md5']
    except (OSError, ValueError, KeyError) as error:
        raise RunnerError(f'{path} has not been built: run build_engine first ({error!r})') \
            from None
    if built_from != packed or not path.exists():
        raise RunnerError(f'{path} was not built from this pack\'s model.onnx: build it again')
    return path


def compare_masks(runner, pack):
    """Return how a runner's masks compare with the pack's.

    {'median_iou', 'min_iou', 'found_by_one': names}. The IoUs are over the frames where both
    found a branch; found_by_one lists the frames where only one did.
    """
    ious, found_by_one = [], []
    for name, image, expected in zip(pack.names, pack.images, pack.masks, strict=True):
        mask = merged_mask(detect(runner, image), image.shape)
        if mask.any() != expected.any():
            found_by_one.append(name)
        elif mask.any():
            ious.append((mask & expected).sum() / (mask | expected).sum())
    return {
        'median_iou': float(np.median(ious)) if ious else None,
        'min_iou': float(np.min(ious)) if ious else None,
        'found_by_one': found_by_one,
    }


def time_frame(runner, image, clock):
    """Return one frame's time per stage in seconds, in STAGES order."""
    start = clock()
    blob, box = preprocess(image, runner.size)
    prepared = clock()
    boxes, prototypes = runner.run(blob)
    ran = clock()
    merged_mask(postprocess(boxes, prototypes, box, image.shape), image.shape)
    done = clock()
    return prepared - start, ran - prepared, done - ran, done - start


def wait_until(due, clock, sleep):
    """Sleep until shortly before due, then loop: sleep alone wakes up late by up to ms."""
    remaining = due - clock()
    if remaining > SPIN:
        sleep(remaining - SPIN)
    while clock() < due:
        pass


def time_frames(runner, images, seconds, fps=None, clock=time.perf_counter, sleep=time.sleep):
    """Time frames for this long, cycling through images. Return an array, a row per frame.

    With fps, a frame starts every 1/fps seconds. One that starts late because the last took too
    long is not caught up on: the next is due 1/fps after it, as a camera's newest frame would be.
    """
    for index in range(WARMUP_FRAMES):
        time_frame(runner, images[index % len(images)], clock)
    rows = []
    end = clock() + seconds
    due = clock()
    while clock() < end:
        if fps is not None:
            wait_until(due, clock, sleep)
            due = max(due, clock()) + 1 / fps
        rows.append(time_frame(runner, images[len(rows) % len(images)], clock))
    if not rows:
        raise RunnerError('no frame was timed: use a longer --seconds')
    return np.array(rows)


def summarize(rows, period=None):
    """Return the milliseconds of each stage, how many frames were late, and any slowdown.

    late is the share of frames whose total is over period seconds. start_p95 and end_p95 are the
    totals of the first and last quarter: a higher end means the Jetson got slower as it warmed.
    """
    ms = rows * 1000
    summary = {
        stage: {'p50': float(np.percentile(column, 50)), 'p95': float(np.percentile(column, 95)),
                'p99': float(np.percentile(column, 99)), 'max': float(column.max())}
        for stage, column in zip(STAGES, ms.T, strict=True)
    }
    total = ms[:, -1]
    quarter = max(1, math.ceil(len(total) / 4))
    summary['frames'] = len(total)
    summary['start_p95'] = float(np.percentile(total[:quarter], 95))
    summary['end_p95'] = float(np.percentile(total[-quarter:], 95))
    if period is not None:
        summary['late'] = float(np.mean(total > period * 1000))
    return summary


def failures(paced, masks, fps, budget_ms):
    """Return why a detector is not good enough, one sentence each; none if it is."""
    reasons = []
    if paced['total']['p95'] > budget_ms:
        reasons.append(f'95th percentile {paced["total"]["p95"]:.1f} ms is over the '
                       f'{budget_ms:g} ms budget')
    if paced['late'] > MAX_LATE:
        reasons.append(f'{paced["late"]:.1%} of frames took longer than one frame at {fps:g} fps')
    if masks['found_by_one']:
        reasons.append(f'{len(masks["found_by_one"])} frames where only one of the engine and '
                       'the ONNX file found a branch')
    if masks['median_iou'] is None or masks['median_iou'] < MIN_MEDIAN_IOU:
        reasons.append(f'median mask IoU with the ONNX file is {masks["median_iou"]}, under '
                       f'{MIN_MEDIAN_IOU}')
    return reasons


def power_mode():
    """Return the Jetson's power mode as nvpmodel prints it, or None elsewhere."""
    try:
        result = subprocess.run(['nvpmodel', '-q'], capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return None
    return ' '.join(result.stdout.split()) or None


def temperatures(root='/sys/class/thermal'):
    """Return each thermal zone's degrees C by name. Zones that cannot be read are left out."""
    found = {}
    for zone in sorted(Path(root).glob('thermal_zone*')):
        try:
            found[(zone / 'type').read_text().strip()] = int((zone / 'temp').read_text()) / 1000
        except (OSError, ValueError):
            continue
    return found


def report(name, summary):
    print(f'{name}: {summary["frames"]} frames')
    print(f'  {"ms":<12}{"p50":>8}{"p95":>8}{"p99":>8}{"max":>8}')
    for stage in STAGES:
        row = summary[stage]
        print(f'  {stage:<12}' + ''.join(f'{row[key]:8.1f}' for key in row))
    print(f'  95th percentile, first to last quarter: {summary["start_p95"]:.1f} to '
          f'{summary["end_p95"]:.1f} ms')


def time_pack(folder, args):
    """Time and check one pack. Print and save the result, and return whether it passed."""
    pack = load_pack(folder)
    if args.backend == 'onnx':
        label, runner = 'onnx', OnnxRunner(Path(folder) / 'model.onnx')
    else:
        label = args.precision
        runner = TensorRtRunner(check_engine(folder, args.precision))
    try:
        print(f'== {Path(folder).name}, {label}, size {runner.size}')
        before = temperatures()
        masks = compare_masks(runner, pack)
        flat_out = summarize(time_frames(runner, pack.images, args.seconds))
        paced = summarize(time_frames(runner, pack.images, args.seconds, args.fps), 1 / args.fps)
        after = temperatures()
    finally:
        runner.close()

    report('flat out', flat_out)
    report(f'paced at {args.fps:g} fps', paced)
    print(f'masks against the ONNX file: median IoU {masks["median_iou"]}, lowest '
          f'{masks["min_iou"]}, found by only one in {len(masks["found_by_one"])} frames')
    reasons = failures(paced, masks, args.fps, args.budget_ms)
    print('PASSED' if not reasons else 'FAILED: ' + '; '.join(reasons))

    now = datetime.now()
    result = {
        'when': now.isoformat(timespec='seconds'), 'machine': platform.machine(),
        'backend': args.backend, 'precision': label, 'size': runner.size,
        'fps': args.fps, 'budget_ms': args.budget_ms, 'seconds': args.seconds,
        'power_mode': power_mode(), 'temperatures_before': before, 'temperatures_after': after,
        'flat_out': flat_out, 'paced': paced, 'masks': masks,
        'passed': not reasons, 'failures': reasons,
    }
    path = Path(folder) / f'timing_{label}_{now:%Y-%m-%dT%H-%M-%S}.json'
    path.write_text(json.dumps(result, indent=2) + '\n')
    print(f'wrote {path}')
    return not reasons


def positive(text):
    value = float(text)
    if not (math.isfinite(value) and value > 0):
        raise argparse.ArgumentTypeError(f'{text} is not a number above 0')
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('packs', nargs='+', type=Path, metavar='PACK',
                        help='folders written by training/pack_for_jetson.py')
    parser.add_argument('--precision', choices=PRECISIONS, default='fp16')
    parser.add_argument('--backend', choices=('tensorrt', 'onnx'), default='tensorrt',
                        help='onnx runs model.onnx on the CPU, to try this without a Jetson')
    parser.add_argument('--fps', type=positive, default=FPS,
                        help=f'the detector\'s rate in flight (default {FPS:g})')
    parser.add_argument('--budget-ms', type=positive, default=BUDGET_MS,
                        help=f'the most the 95th percentile may be (default {BUDGET_MS:g})')
    parser.add_argument('--seconds', type=positive, default=60.0,
                        help='how long each of the two runs lasts (default 60)')
    args = parser.parse_args(argv)
    try:
        # A list, so that every pack is timed even after one has failed.
        passed = [time_pack(pack, args) for pack in args.packs]
    except RunnerError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    return 0 if all(passed) else 1


if __name__ == '__main__':
    sys.exit(main())
