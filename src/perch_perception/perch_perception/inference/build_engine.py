"""Build a TensorRT engine from a run's ONNX file. Run it on the Jetson.

    python3 -m perch_perception.inference.build_engine ~/vespr_engines/2026-12-01_640_01

The folder is one written by training/pack_for_jetson.py. The engine goes next to its model.onnx
as model_fp16.engine (or model_fp32.engine with --precision fp32), with a .json of what built it.
It takes a few minutes, and the engine only runs on the TensorRT version and GPU that built it,
so build it again after updating JetPack.
"""

import argparse
import hashlib
import json
import sys
import time
from datetime import datetime
from pathlib import Path

from perch_perception.inference.runners import RunnerError, import_tensorrt

PRECISIONS = ('fp16', 'fp32')


def engine_path(pack, precision):
    return Path(pack) / f'model_{precision}.engine'


def build_engine(pack, precision='fp16'):
    """Build the engine of a pack. Return what built it, as also written to its .json."""
    trt = import_tensorrt()
    onnx = Path(pack) / 'model.onnx'
    try:
        model = onnx.read_bytes()
    except OSError as error:
        raise RunnerError(f'{onnx} cannot be read: {error}') from None

    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    network = builder.create_network()
    parser = trt.OnnxParser(network, logger)
    if not parser.parse(model):
        errors = '; '.join(str(parser.get_error(i)) for i in range(parser.num_errors))
        raise RunnerError(f'TensorRT {trt.__version__} cannot read {onnx}: {errors}')
    config = builder.create_builder_config()
    if precision == 'fp16':
        # Layers may use 16-bit floats; the input and outputs stay 32-bit. Newer TensorRT calls
        # this flag deprecated; if a version has dropped it, say so instead of building FP32.
        if not hasattr(trt.BuilderFlag, 'FP16'):
            raise RunnerError(f'TensorRT {trt.__version__} has no FP16 build flag. Use '
                              '--precision fp32 for now.')
        config.set_flag(trt.BuilderFlag.FP16)

    start = time.perf_counter()
    engine = builder.build_serialized_network(network, config)
    if engine is None:
        raise RunnerError('TensorRT could not build the engine; its messages above say why')
    seconds = time.perf_counter() - start

    path = engine_path(pack, precision)
    path.write_bytes(bytes(engine))
    record = {
        'engine': path.name,
        'precision': precision,
        'tensorrt': trt.__version__,
        'onnx_md5': hashlib.md5(model).hexdigest(),
        'build_seconds': round(seconds, 1),
        'built': datetime.now().isoformat(timespec='seconds'),
    }
    path.with_suffix('.json').write_text(json.dumps(record, indent=2) + '\n')
    return record


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('packs', nargs='+', type=Path, metavar='PACK',
                        help='folders written by training/pack_for_jetson.py')
    parser.add_argument('--precision', choices=PRECISIONS, default='fp16',
                        help='fp16 (default) is faster; fp32 shows what that costs in accuracy')
    args = parser.parse_args(argv)
    try:
        for pack in args.packs:
            print(f'building {engine_path(pack, args.precision)}, a few minutes...', flush=True)
            record = build_engine(pack, args.precision)
            print(f'built in {record["build_seconds"]} s with TensorRT {record["tensorrt"]}')
    except RunnerError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
