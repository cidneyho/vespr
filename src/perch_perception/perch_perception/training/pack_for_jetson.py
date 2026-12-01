"""Pack an exported run into a small folder for building and timing its engine on the Jetson.

    python -m perch_perception.training.pack_for_jetson 2026-12-01_416_01 2026-12-01_640_01

The Jetson has neither the dataset nor ultralytics. The pack, in jetson/<run>/ of the dataset
folder, holds what it needs: the run's ONNX file, some val frames, the mask the ONNX file gives
for each (computed here, with onnxruntime) and pack.json. Copy it over:

    rsync -a ~/vespr_dataset/jetson/ perch@192.168.55.1:vespr_engines/

Only val frames are packed, never hold or test.
"""

import argparse
import hashlib
import json
import shutil
import sys
from pathlib import Path

import numpy as np

from perch_perception.training.dataset import (
    DEFAULT_DATASET, Dataset, DatasetError, check_splits, labeled_frames, run_files)
from perch_perception.training.export_model import check_frames

FRAMES = 30


def pack_run(dataset, run, count=FRAMES):
    """Write a run's pack and return its folder, replacing an older one.

    Raises LeakageError if a held-out clip was used by a run, and DatasetError if the run is
    missing or not exported, or val has no labeled frames.
    """
    # Imported here: they need cv2 and onnxruntime, which the rest of training/ does not.
    import cv2

    from perch_perception.inference.runners import OnnxRunner
    from perch_perception.inference.yolo_seg import detect, merged_mask

    check_splits(dataset)
    run_dir, weights, image_size = run_files(dataset, run)
    onnx = weights.with_suffix('.onnx')
    if not onnx.exists():
        raise DatasetError(f'run {run} has no {onnx.name}: run export_model on it first')
    val = labeled_frames(dataset, 'val')
    if not val:
        raise DatasetError(f'{dataset.root} has no labeled frames in val clips yet')

    pack = dataset.root / 'jetson' / run
    if pack.exists():
        shutil.rmtree(pack)
    (pack / 'frames').mkdir(parents=True)
    (pack / 'masks').mkdir()
    shutil.copyfile(onnx, pack / 'model.onnx')

    runner = OnnxRunner(onnx)
    frames = []
    for row in check_frames(dataset, val, count):
        name = f'{row.frame_id}.png'
        shutil.copyfile(dataset.image_path(row.frame_id), pack / 'frames' / name)
        image = cv2.imread(str(pack / 'frames' / name), cv2.IMREAD_GRAYSCALE)
        detections = detect(runner, image)
        mask = merged_mask(detections, image.shape).astype(np.uint8) * 255
        cv2.imwrite(str(pack / 'masks' / name), mask)
        frames.append({'name': name, 'detections': len(detections)})
    info = {
        'run': run,
        'image_size': image_size,
        'onnx_md5': hashlib.md5(onnx.read_bytes()).hexdigest(),
        'frames': frames,
    }
    (pack / 'pack.json').write_text(json.dumps(info, indent=2) + '\n')
    return pack


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('runs', nargs='+', metavar='RUN',
                        help='run names, the folders in <dataset>/runs')
    parser.add_argument('--dataset', type=Path, default=DEFAULT_DATASET,
                        help=f'dataset folder (default {DEFAULT_DATASET})')
    parser.add_argument('--frames', type=int, default=FRAMES,
                        help=f'val frames to pack, spread across the clips (default {FRAMES})')
    args = parser.parse_args(argv)
    try:
        for run in args.runs:
            print(f'wrote {pack_run(Dataset(args.dataset), run, args.frames)}')
    except DatasetError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
