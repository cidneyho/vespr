"""Run the branch network: with TensorRT on the Jetson, or with ONNX Runtime anywhere.

Both runners have .size (the square input's side) and .run(blob), which returns
(boxes, prototypes) as NumPy arrays; see yolo_seg.py. tensorrt and onnxruntime are imported only
when a runner is made, so this module loads on a machine with neither.

The TensorRT runner reaches the GPU through CUDA's own C library with ctypes, so it needs no
Python package besides tensorrt.
"""

import ctypes
import ctypes.util

import numpy as np

INPUT_NAME = 'images'
OUTPUT_NAMES = ('output0', 'output1')  # boxes, prototypes
HOST_TO_DEVICE, DEVICE_TO_HOST = 1, 2  # cudaMemcpyKind


class RunnerError(Exception):
    """The network cannot be loaded or run; the message says why and what to do."""


class OnnxRunner:
    """Run best.onnx on the CPU. The reference the engine's masks are compared with."""

    def __init__(self, path):
        try:
            import onnxruntime
        except ImportError:
            raise RunnerError('onnxruntime is not installed: pip install onnxruntime') from None
        self._session = onnxruntime.InferenceSession(str(path),
                                                     providers=['CPUExecutionProvider'])
        self.size = self._session.get_inputs()[0].shape[-1]

    def run(self, blob):
        return tuple(self._session.run(list(OUTPUT_NAMES), {INPUT_NAME: blob}))

    def close(self):
        self._session = None


class Cuda:
    """The few CUDA runtime calls the TensorRT runner needs, from libcudart."""

    def __init__(self, library=None):
        if library is None:
            names = ['libcudart.so', 'libcudart.so.13', 'libcudart.so.12',
                     ctypes.util.find_library('cudart')]
            for name in filter(None, names):
                try:
                    library = ctypes.CDLL(name)
                    break
                except OSError:
                    continue
            else:
                raise RunnerError('CUDA\'s libcudart was not found. On the Jetson: '
                                  'sudo apt install nvidia-jetpack, or add the folder it is in '
                                  'to LD_LIBRARY_PATH.')
        self._library = library
        # Without these, ctypes passes 64-bit sizes as 32-bit ints.
        pointer, size = ctypes.c_void_p, ctypes.c_size_t
        for name, types in {
            'cudaSetDevice': [ctypes.c_int],
            'cudaMalloc': [ctypes.POINTER(pointer), size],
            'cudaFree': [pointer],
            'cudaMemcpyAsync': [pointer, pointer, size, ctypes.c_int, pointer],
            'cudaStreamCreate': [ctypes.POINTER(pointer)],
            'cudaStreamSynchronize': [pointer],
            'cudaStreamDestroy': [pointer],
        }.items():
            function = getattr(library, name)
            function.argtypes = types
            function.restype = ctypes.c_int

    def call(self, name, *args):
        status = getattr(self._library, name)(*args)
        if status != 0:
            raise RunnerError(f'{name} failed with CUDA error {status}')

    def malloc(self, size):
        address = ctypes.c_void_p()
        self.call('cudaMalloc', ctypes.byref(address), size)
        return address.value

    def stream(self):
        stream = ctypes.c_void_p()
        self.call('cudaStreamCreate', ctypes.byref(stream))
        return stream.value


def import_tensorrt():
    """Return the tensorrt module, or raise RunnerError saying how to install it."""
    try:
        import tensorrt
    except ImportError as error:
        raise RunnerError(
            f'the tensorrt Python module cannot be imported ({error}). On the Jetson: '
            'sudo apt install python3-libnvinfer, and run this with the system python3, or with '
            'a venv made with --system-site-packages.') from None
    return tensorrt


class TensorRtRunner:
    """Run an engine file built by build_engine.py, on the machine that built it."""

    def __init__(self, path, cuda=None):
        trt = import_tensorrt()
        self._closed = True  # until everything below exists
        self._cuda = Cuda() if cuda is None else cuda
        self._cuda.call('cudaSetDevice', 0)
        # Kept, because TensorRT's objects use the runtime that made them.
        self._runtime = trt.Runtime(trt.Logger(trt.Logger.ERROR))
        with open(path, 'rb') as file:
            self._engine = self._runtime.deserialize_cuda_engine(file.read())
        if self._engine is None:
            raise RunnerError(f'{path} cannot be loaded. An engine only runs on the TensorRT '
                              'version and GPU it was built for: build it again.')
        self._context = self._engine.create_execution_context()
        self._stream = self._cuda.stream()
        self._addresses, self._outputs = {}, {}
        for name in (INPUT_NAME, *OUTPUT_NAMES):
            shape = tuple(self._engine.get_tensor_shape(name))
            dtype = np.dtype(trt.nptype(self._engine.get_tensor_dtype(name)))
            # Output arrays are reused for every frame; run() returns copies.
            array = np.zeros(shape, dtype=dtype)
            self._addresses[name] = self._cuda.malloc(array.nbytes)
            self._context.set_tensor_address(name, self._addresses[name])
            if name == INPUT_NAME:
                self._input_type = dtype
                self._input_shape = shape
            else:
                self._outputs[name] = array
        self.size = self._input_shape[-1]
        self._closed = False

    def run(self, blob):
        blob = np.ascontiguousarray(blob, dtype=self._input_type)
        if blob.shape != self._input_shape:
            raise RunnerError(f'the engine takes {self._input_shape}, not {blob.shape}')
        cuda = self._cuda
        cuda.call('cudaMemcpyAsync', self._addresses[INPUT_NAME], blob.ctypes.data, blob.nbytes,
                  HOST_TO_DEVICE, self._stream)
        if not self._context.execute_async_v3(self._stream):
            raise RunnerError('the engine failed to run')
        for name, array in self._outputs.items():
            cuda.call('cudaMemcpyAsync', array.ctypes.data, self._addresses[name], array.nbytes,
                      DEVICE_TO_HOST, self._stream)
        # Waits for the upload, the network and the downloads, so a timing covers all three.
        cuda.call('cudaStreamSynchronize', self._stream)
        return tuple(self._outputs[name].copy() for name in OUTPUT_NAMES)

    def close(self):
        """Free the GPU memory. Safe to call more than once."""
        if self._closed:
            return
        self._closed = True
        del self._context, self._engine
        for address in self._addresses.values():
            self._cuda.call('cudaFree', address)
        self._cuda.call('cudaStreamDestroy', self._stream)
