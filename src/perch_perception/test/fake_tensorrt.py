"""A stand-in for the tensorrt module and CUDA's library, for tests on machines without a GPU.

It checks the calls fit together (names, shapes, sizes, order). It cannot show that real TensorRT
accepts them. The fake "GPU" is ordinary memory, and the fake engine returns the input's mean in
output0 and its maximum in output1.
"""

import ctypes
import types

import numpy as np

SHAPES = {'images': (1, 3, 8, 8), 'output0': (1, 37, 5), 'output1': (1, 32, 2, 2)}


class FakeLibrary:
    """libcudart's functions, on host memory. Each can be made to fail with fail[name] = code."""

    def __init__(self):
        self.buffers = {}
        self.fail = {}
        self.calls = []
        self.freed = []

        def record(name, work=lambda *args: None):
            def function(*args):
                self.calls.append(name)
                if name not in self.fail:
                    work(*args)
                return self.fail.get(name, 0)
            return function

        self.cudaSetDevice = record('cudaSetDevice')
        self.cudaMalloc = record('cudaMalloc', self._malloc)
        self.cudaFree = record('cudaFree', self.freed.append)
        self.cudaMemcpyAsync = record(
            'cudaMemcpyAsync', lambda to, source, size, kind, stream:
            ctypes.memmove(to, source, size))
        self.cudaStreamCreate = record('cudaStreamCreate', self._stream)
        self.cudaStreamSynchronize = record('cudaStreamSynchronize')
        self.cudaStreamDestroy = record('cudaStreamDestroy')

    def _malloc(self, out, size):
        buffer = ctypes.create_string_buffer(size)
        address = ctypes.addressof(buffer)
        self.buffers[address] = buffer
        out._obj.value = address

    def _stream(self, out):
        out._obj.value = 1234


class FakeContext:

    def __init__(self):
        self.addresses = {}
        self.works = True

    def set_tensor_address(self, name, address):
        self.addresses[name] = address

    def _array(self, name):
        count = int(np.prod(SHAPES[name]))
        kind = ctypes.c_float * count
        return np.frombuffer(kind.from_address(self.addresses[name]), dtype=np.float32)

    def execute_async_v3(self, stream):
        assert stream == 1234
        image = self._array('images')
        self._array('output0')[:] = image.mean()
        self._array('output1')[:] = image.max()
        return self.works


class FakeEngine:

    def __init__(self):
        self.context = FakeContext()

    def create_execution_context(self):
        return self.context

    def get_tensor_shape(self, name):
        return SHAPES[name]

    def get_tensor_dtype(self, name):
        return 'FLOAT'


def make_fake_tensorrt(parses=True, builds=True, loads=True, fp16=True):
    """Return (module, log): a fake tensorrt module, and what was asked of it."""
    log = types.SimpleNamespace(flags=[], engine=FakeEngine())

    class Logger:
        ERROR, WARNING = 'error', 'warning'

        def __init__(self, level):
            self.level = level

    class OnnxParser:
        num_errors = 1

        def __init__(self, network, logger):
            pass

        def parse(self, model):
            return parses

        def get_error(self, index):
            return 'unknown operator'

    class Builder:

        def __init__(self, logger):
            pass

        def create_network(self):
            return 'network'

        def create_builder_config(self):
            return types.SimpleNamespace(set_flag=log.flags.append)

        def build_serialized_network(self, network, config):
            return bytearray(b'engine') if builds else None

    class Runtime:

        def __init__(self, logger):
            pass

        def deserialize_cuda_engine(self, data):
            return log.engine if loads else None

    flags = types.SimpleNamespace(FP16='fp16') if fp16 else types.SimpleNamespace()
    module = types.SimpleNamespace(
        __version__='10.16.2', Logger=Logger, OnnxParser=OnnxParser, Builder=Builder,
        Runtime=Runtime, BuilderFlag=flags, nptype=lambda kind: np.float32)
    return module, log
