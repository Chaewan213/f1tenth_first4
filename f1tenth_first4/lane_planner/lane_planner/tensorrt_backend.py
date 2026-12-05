"""TensorRT 10 named-I/O runner; CUDA runtime via ctypes, no PyCUDA dependency.

Only fixed-shape float32 device I/O is supported. Copies and execution are
synchronized before returning. This runner is single-callback/single-thread only.
"""
import ctypes as C
import ctypes.util
from pathlib import Path

import numpy as np


class CudaRuntime:
    def __init__(self):
        candidates = [ctypes.util.find_library('cudart'), 'libcudart.so.12',
                      '/usr/local/cuda/lib64/libcudart.so',
                      '/usr/local/cuda/targets/aarch64-linux/lib/libcudart.so']
        self.lib = None
        for candidate in candidates:
            if candidate:
                try:
                    self.lib = C.CDLL(candidate)
                    break
                except OSError:
                    pass
        if self.lib is None:
            raise RuntimeError('CUDA runtime library libcudart could not be loaded')
        signatures = {
            'cudaMalloc': [C.POINTER(C.c_void_p), C.c_size_t],
            'cudaFree': [C.c_void_p],
            'cudaMemcpy': [C.c_void_p, C.c_void_p, C.c_size_t, C.c_int],
            'cudaStreamCreate': [C.POINTER(C.c_void_p)],
            'cudaStreamSynchronize': [C.c_void_p],
            'cudaStreamDestroy': [C.c_void_p],
        }
        for name, types in signatures.items():
            function = getattr(self.lib, name)
            function.argtypes = types
            function.restype = C.c_int
        self.lib.cudaGetErrorString.argtypes = [C.c_int]
        self.lib.cudaGetErrorString.restype = C.c_char_p

    def check(self, code):
        if code != 0:
            description = self.lib.cudaGetErrorString(code)
            raise RuntimeError(f'CUDA error {code}: {description.decode() if description else "unknown"}')

    def malloc(self, size):
        pointer = C.c_void_p()
        self.check(self.lib.cudaMalloc(C.byref(pointer), size))
        return int(pointer.value)

    def free(self, pointer):
        self.check(self.lib.cudaFree(C.c_void_p(pointer)))

    def stream_create(self):
        stream = C.c_void_p()
        self.check(self.lib.cudaStreamCreate(C.byref(stream)))
        return int(stream.value)

    def stream_sync(self, stream):
        self.check(self.lib.cudaStreamSynchronize(C.c_void_p(stream)))

    def stream_destroy(self, stream):
        self.check(self.lib.cudaStreamDestroy(C.c_void_p(stream)))

    def upload(self, device_pointer, array):
        self.check(self.lib.cudaMemcpy(C.c_void_p(device_pointer), C.c_void_p(array.ctypes.data),
                                       array.nbytes, 1))  # cudaMemcpyHostToDevice

    def download(self, array, device_pointer):
        self.check(self.lib.cudaMemcpy(C.c_void_p(array.ctypes.data), C.c_void_p(device_pointer),
                                       array.nbytes, 2))  # cudaMemcpyDeviceToHost


class TensorRTEngine:
    def __init__(self, engine_path, cuda_runtime=None):
        import tensorrt as trt
        self.cuda = cuda_runtime if cuda_runtime is not None else CudaRuntime()
        self.allocations = []
        self.stream = None
        self.context = None
        self.closed = False
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(Path(engine_path).expanduser().read_bytes())
        if self.engine is None:
            raise RuntimeError('TensorRT engine could not be deserialized on this Jetson')
        names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        inputs = [n for n in names if self.engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT]
        outputs = [n for n in names if self.engine.get_tensor_mode(n) == trt.TensorIOMode.OUTPUT]
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError('Engine must have exactly one input and one output')
        self.input_name, self.output_name = inputs[0], outputs[0]
        self.input_shape = tuple(self.engine.get_tensor_shape(self.input_name))
        self.output_shape = tuple(self.engine.get_tensor_shape(self.output_name))
        if (len(self.input_shape) != 4 or self.input_shape[:2] != (1, 3) or
                any(d <= 0 for d in self.input_shape) or len(self.output_shape) != 2 or
                self.output_shape[0] != 1 or self.output_shape[1] <= 0 or self.output_shape[1] % 2):
            raise ValueError('Engine requires static NCHW input and output (1, 2N)')
        for name in names:
            if np.dtype(trt.nptype(self.engine.get_tensor_dtype(name))) != np.dtype(np.float32):
                raise ValueError('Only float32 input/output tensors are supported')
            if self.engine.get_tensor_location(name) != trt.TensorLocation.DEVICE:
                raise ValueError('Expected device-located I/O tensors')
        self.context = self.engine.create_execution_context()
        if self.context is None:
            raise RuntimeError('Could not create TensorRT execution context')
        self.output = np.empty(self.output_shape, dtype=np.float32)
        try:
            self.input_pointer = self.cuda.malloc(int(np.prod(self.input_shape)) * 4)
            self.allocations.append(self.input_pointer)
            self.output_pointer = self.cuda.malloc(self.output.nbytes)
            self.allocations.append(self.output_pointer)
            for name, pointer in ((self.input_name, self.input_pointer), (self.output_name, self.output_pointer)):
                if not self.context.set_tensor_address(name, pointer):
                    raise RuntimeError(f'Could not bind TensorRT tensor: {name}')
            self.stream = self.cuda.stream_create()
        except Exception:
            self.close()
            raise
        self.provider = f'TensorRT {trt.__version__} GPU'

    def predict_tensor(self, tensor):
        if self.closed:
            raise RuntimeError('TensorRT engine is closed')
        if tensor.shape != self.input_shape or tensor.dtype != np.float32:
            raise ValueError('Tensor does not match engine input shape/dtype')
        tensor = np.ascontiguousarray(tensor)
        self.cuda.upload(self.input_pointer, tensor)
        if not self.context.execute_async_v3(stream_handle=self.stream):
            raise RuntimeError('TensorRT execute_async_v3 failed')
        self.cuda.stream_sync(self.stream)
        self.cuda.download(self.output, self.output_pointer)
        if not np.isfinite(self.output).all():
            raise ValueError('TensorRT returned NaN or infinity')
        return self.output.copy()

    def close(self):
        if self.closed:
            return
        if self.stream is not None:
            self.cuda.stream_sync(self.stream)
        self.context = None
        for pointer in self.allocations:
            self.cuda.free(pointer)
        self.allocations.clear()
        if self.stream is not None:
            self.cuda.stream_destroy(self.stream)
            self.stream = None
        self.engine = None
        self.runtime = None
        self.closed = True

    def __del__(self):
        if hasattr(self, 'allocations'):
            try:
                self.close()
            except Exception:
                pass
