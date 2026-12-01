"""Tests for inference/runners.py and build_engine.py, with a fake TensorRT (fake_tensorrt.py).

They check our side of the calls. Only the Jetson can show that real TensorRT accepts them.
"""

import json

import numpy as np
import pytest
from fake_tensorrt import FakeLibrary, make_fake_tensorrt

from perch_perception.inference import build_engine as build_module
from perch_perception.inference import runners
from perch_perception.inference.build_engine import build_engine, main
from perch_perception.inference.runners import Cuda, RunnerError, TensorRtRunner


@pytest.fixture
def fake(monkeypatch):
    """Install a fake tensorrt module, and return a function to install another."""
    def install(**kwargs):
        module, log = make_fake_tensorrt(**kwargs)
        monkeypatch.setattr(runners, 'import_tensorrt', lambda: module)
        monkeypatch.setattr(build_module, 'import_tensorrt', lambda: module)
        return log
    return install


@pytest.fixture
def engine_file(tmp_path):
    path = tmp_path / 'model_fp16.engine'
    path.write_bytes(b'engine')
    return path


def test_a_frame_goes_to_the_engine_and_its_outputs_come_back(fake, engine_file):
    fake()
    runner = TensorRtRunner(engine_file, Cuda(FakeLibrary()))
    blob = np.arange(192, dtype=np.float32).reshape(1, 3, 8, 8)

    boxes, prototypes = runner.run(blob)

    assert runner.size == 8
    assert boxes.shape == (1, 37, 5) and prototypes.shape == (1, 32, 2, 2)
    assert boxes[0, 0, 0] == pytest.approx(blob.mean())
    assert prototypes[0, 0, 0, 0] == 191


def test_outputs_are_not_overwritten_by_the_next_frame(fake, engine_file):
    fake()
    runner = TensorRtRunner(engine_file, Cuda(FakeLibrary()))

    first, _ = runner.run(np.ones((1, 3, 8, 8), dtype=np.float32))
    runner.run(np.zeros((1, 3, 8, 8), dtype=np.float32))

    assert first[0, 0, 0] == 1.0


def test_the_stream_is_waited_for_after_the_last_download(fake, engine_file):
    fake()
    library = FakeLibrary()
    runner = TensorRtRunner(engine_file, Cuda(library))
    library.calls.clear()

    runner.run(np.ones((1, 3, 8, 8), dtype=np.float32))

    assert library.calls == ['cudaMemcpyAsync'] * 3 + ['cudaStreamSynchronize']


def test_an_input_of_the_wrong_size_is_an_error(fake, engine_file):
    fake()
    runner = TensorRtRunner(engine_file, Cuda(FakeLibrary()))

    with pytest.raises(RunnerError, match='takes'):
        runner.run(np.ones((1, 3, 4, 4), dtype=np.float32))


def test_closing_twice_frees_the_memory_once(fake, engine_file):
    fake()
    library = FakeLibrary()
    runner = TensorRtRunner(engine_file, Cuda(library))

    runner.close()
    runner.close()

    assert sorted(library.freed) == sorted(library.buffers)


def test_a_failing_cuda_call_is_an_error_with_its_code(fake, engine_file):
    fake()
    library = FakeLibrary()
    library.fail['cudaMalloc'] = 2

    with pytest.raises(RunnerError, match='cudaMalloc failed with CUDA error 2'):
        TensorRtRunner(engine_file, Cuda(library))


def test_an_engine_that_fails_to_run_is_an_error(fake, engine_file):
    log = fake()
    log.engine.context.works = False
    runner = TensorRtRunner(engine_file, Cuda(FakeLibrary()))

    with pytest.raises(RunnerError, match='failed to run'):
        runner.run(np.ones((1, 3, 8, 8), dtype=np.float32))


def test_an_engine_from_another_tensorrt_says_to_build_it_again(fake, engine_file):
    fake(loads=False)

    with pytest.raises(RunnerError, match='build it again'):
        TensorRtRunner(engine_file, Cuda(FakeLibrary()))


def test_a_machine_without_tensorrt_is_told_how_to_install_it():
    try:
        import tensorrt  # noqa: F401
        pytest.skip('tensorrt is installed here')
    except ImportError:
        pass

    with pytest.raises(RunnerError, match='python3-libnvinfer'):
        runners.import_tensorrt()


def test_building_writes_the_engine_and_what_built_it(fake, tmp_path):
    log = fake()
    (tmp_path / 'model.onnx').write_bytes(b'model')

    build_engine(tmp_path)

    assert (tmp_path / 'model_fp16.engine').read_bytes() == b'engine'
    record = json.loads((tmp_path / 'model_fp16.json').read_text())
    assert record['tensorrt'] == '10.16.2'
    assert record['precision'] == 'fp16'
    assert log.flags == ['fp16']


def test_fp32_does_not_set_the_fp16_flag(fake, tmp_path):
    log = fake()
    (tmp_path / 'model.onnx').write_bytes(b'model')

    build_engine(tmp_path, 'fp32')

    assert log.flags == []
    assert (tmp_path / 'model_fp32.engine').exists()


@pytest.mark.parametrize('options, message', [
    ({'parses': False}, 'unknown operator'),
    ({'builds': False}, 'could not build'),
    ({'fp16': False}, 'no FP16 build flag'),
])
def test_a_failed_build_is_an_error_and_writes_no_engine(fake, tmp_path, options, message, capsys):
    fake(**options)
    (tmp_path / 'model.onnx').write_bytes(b'model')

    assert main([str(tmp_path)]) == 1

    assert message in capsys.readouterr().err
    assert not (tmp_path / 'model_fp16.engine').exists()


def test_building_without_a_model_is_an_error(fake, tmp_path):
    fake()

    with pytest.raises(RunnerError, match='model.onnx cannot be read'):
        build_engine(tmp_path)
