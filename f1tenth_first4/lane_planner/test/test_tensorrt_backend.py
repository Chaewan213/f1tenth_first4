"""TensorRT runner contracts with fake engine/CUDA; real GPU check is separate."""
import ctypes
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lane_planner.tensorrt_backend import TensorRTEngine


class FakeCuda:
    def __init__(self, fail_second=False):
        self.buffers = {}
        self.events = []
        self.fail_second = fail_second

    def malloc(self, size):
        if self.fail_second and self.buffers:
            raise RuntimeError('allocation failed')
        buf = ctypes.create_string_buffer(size)
        pointer = ctypes.addressof(buf)
        self.buffers[pointer] = buf
        return pointer

    def free(self, pointer):
        del self.buffers[pointer]

    def stream_create(self):
        return 123

    def stream_sync(self, stream):
        assert stream == 123
        self.events.append('sync')

    def stream_destroy(self, stream):
        assert stream == 123

    def upload(self, pointer, array):
        self.events.append('upload')
        ctypes.memmove(pointer, array.ctypes.data, array.nbytes)

    def download(self, array, pointer):
        self.events.append('download')
        ctypes.memmove(array.ctypes.data, pointer, array.nbytes)


def install_fake_trt(monkeypatch, cuda, count=1):
    class Context:
        fail = False

        def __init__(self):
            self.addresses = {}

        def set_tensor_address(self, name, pointer):
            self.addresses[name] = pointer
            return True

        def execute_async_v3(self, stream_handle):
            assert stream_handle == 123
            cuda.events.append('execute')
            if self.fail:
                return False
            first = ctypes.c_float.from_address(self.addresses['bev']).value
            values = (np.arange(count * 2, dtype=np.float32) * 0.25 + first)
            ctypes.memmove(self.addresses['wp'], values.ctypes.data, values.nbytes)
            return True

    class Engine:
        num_io_tensors = 2

        def get_tensor_name(self, i): return ['bev', 'wp'][i]
        def get_tensor_mode(self, name): return 'input' if name == 'bev' else 'output'
        def get_tensor_shape(self, name): return (1, 3, 2, 2) if name == 'bev' else (1, count * 2)
        def get_tensor_dtype(self, name): return 'float32'
        def get_tensor_location(self, name): return 'device'
        def create_execution_context(self): return Context()

    class Logger:
        WARNING = 1
        def __init__(self, level): pass

    class Runtime:
        def __init__(self, logger): pass
        def deserialize_cuda_engine(self, data): return Engine()

    monkeypatch.setitem(sys.modules, 'tensorrt', SimpleNamespace(
        Logger=Logger, Runtime=Runtime, __version__='10.3.mock', nptype=lambda dtype: np.float32,
        TensorIOMode=SimpleNamespace(INPUT='input', OUTPUT='output'),
        TensorLocation=SimpleNamespace(DEVICE='device')))


@pytest.mark.parametrize('count', [1, 7])
def test_runner_copy_order_shape_and_owned_output(tmp_path, monkeypatch, count):
    path = tmp_path / 'model.engine'
    path.write_bytes(b'fake')
    cuda = FakeCuda()
    install_fake_trt(monkeypatch, cuda, count)
    runner = TensorRTEngine(path, cuda)
    tensor = np.ones((1, 3, 2, 2), np.float32)
    first = runner.predict_tensor(tensor)
    np.testing.assert_allclose(first, (np.arange(count * 2) * 0.25 + 1).reshape(1, -1))
    assert cuda.events == ['upload', 'execute', 'sync', 'download']
    runner.predict_tensor(tensor * 2)
    assert first[0, 0] == 1  # Next inference must not overwrite the caller's result.
    runner.close()
    assert not cuda.buffers
    runner.close()  # idempotent cleanup
    with pytest.raises(RuntimeError, match='closed'):
        runner.predict_tensor(tensor)


def test_failed_second_allocation_frees_first(tmp_path, monkeypatch):
    path = tmp_path / 'model.engine'; path.write_bytes(b'fake')
    cuda = FakeCuda(fail_second=True)
    install_fake_trt(monkeypatch, cuda)
    with pytest.raises(RuntimeError, match='allocation failed'):
        TensorRTEngine(path, cuda)
    assert not cuda.buffers


def test_bad_input_and_execution_failure(tmp_path, monkeypatch):
    path = tmp_path / 'model.engine'; path.write_bytes(b'fake')
    cuda = FakeCuda()
    install_fake_trt(monkeypatch, cuda)
    runner = TensorRTEngine(path, cuda)
    for value in (np.zeros((1, 3, 2, 3), np.float32), np.zeros((1, 3, 2, 2), np.float64)):
        with pytest.raises(ValueError):
            runner.predict_tensor(value)
    assert cuda.events == []
    runner.context.fail = True
    with pytest.raises(RuntimeError, match='execute_async_v3'):
        runner.predict_tensor(np.zeros((1, 3, 2, 2), np.float32))
    runner.close()
