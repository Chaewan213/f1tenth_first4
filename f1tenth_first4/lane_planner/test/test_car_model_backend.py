"""ROS-free checks for bundle calibration, model I/O and ROS image decoding."""
import hashlib
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lane_planner.car_model_backend import CarModelBackend, to_bgr
from lane_planner.lane_core import LaneParams, vehicle_to_bev


def make_bundle(directory, count=1):
    onnx = pytest.importorskip('onnx')
    pytest.importorskip('onnxruntime')
    from onnx import TensorProto, helper, numpy_helper
    values = np.arange(count * 2, dtype=np.float32).reshape(1, -1) / 10
    graph = helper.make_graph([
        helper.make_node('Constant', [], ['wp'], value=numpy_helper.from_array(values)),
    ], 'test', [helper.make_tensor_value_info('bev', TensorProto.FLOAT, [1, 3, 8, 6])],
        [helper.make_tensor_value_info('wp', TensorProto.FLOAT, [1, count * 2])])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 17)])
    model.ir_version = 8
    onnx.save(model, directory / 'model.onnx')
    config = {
        'bev': {'x_range_m': [0.2, 0.28], 'y_range_m': [-0.03, 0.03], 'resolution_m': 0.01},
        'camera': {'image_width': 12, 'image_height': 8, 'offset_x_m': 0.255},
        'lane': {'color_floor': [128, 128, 128]},
        'waypoints': {'norm_m': 2.0},
    }
    manifest = {'file': 'model.onnx', 'config': config,
                'sha256': hashlib.sha256((directory / 'model.onnx').read_bytes()).hexdigest()}
    (directory / 'checkpoint.json').write_text(json.dumps(manifest), encoding='utf-8')
    calibration = {'image_width': 48, 'image_height': 32,
                   'camera_matrix': {'data': [40, 0, 24, 0, 40, 16, 0, 0, 1]},
                   'distortion_coefficients': {'data': [0, 0, 0, 0, 0]}}
    (directory / 'ost.yaml').write_text(yaml.safe_dump(calibration), encoding='utf-8')
    np.save(directory / 'H_i2g.npy', np.eye(3))
    return values


@pytest.mark.parametrize('count', [1, 7])
def test_bundle_output_and_base_link_origin(tmp_path, count):
    values = make_bundle(tmp_path, count)
    backend = CarModelBackend(tmp_path)
    assert backend.point_count == count
    bev = backend.bev(np.full((32, 48, 3), 128, np.uint8))
    assert bev.shape == (8, 6, 3)
    # norm_m is applied, but camera offset must NOT be added again.
    np.testing.assert_allclose(backend.predict(bev), values.reshape(-1, 2) * 2)
    with pytest.raises(ValueError):
        backend.bev(np.zeros((31, 48, 3), np.uint8))
    with pytest.raises(ValueError):
        backend.predict(np.zeros((7, 6, 3), np.uint8))


def test_hash_mismatch(tmp_path):
    make_bundle(tmp_path)
    with (tmp_path / 'model.onnx').open('ab') as stream:
        stream.write(b'corrupted')
    with pytest.raises(ValueError, match='SHA256'):
        CarModelBackend(tmp_path)


def test_input_shape_must_match_bev(tmp_path):
    make_bundle(tmp_path)
    p = tmp_path / 'checkpoint.json'
    data = json.loads(p.read_text())
    data['config']['bev']['x_range_m'][1] = 0.30
    p.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='Model input'):
        CarModelBackend(tmp_path)


def test_debug_coordinates_use_manifest(tmp_path):
    make_bundle(tmp_path)
    p = CarModelBackend(tmp_path).lane_params(LaneParams())
    assert (p.bev_height, p.bev_width) == (8, 6)
    u, v = vehicle_to_bev(np.array([0.24]), np.array([0.01]), p)
    np.testing.assert_allclose([u[0], v[0]], [2.0, 4.0])


@pytest.mark.parametrize('encoding', ['bgr8', 'rgb8'])
def test_colour_image_row_padding(encoding):
    bgr = np.array([[[10, 80, 230], [50, 90, 170]]], np.uint8)
    image = bgr if encoding == 'bgr8' else bgr[:, :, ::-1]
    msg = SimpleNamespace(encoding=encoding, height=1, width=2, step=8,
                          data=image.tobytes() + b'\x00\x00')
    np.testing.assert_array_equal(to_bgr(msg), bgr)


def test_bayer_yellow_stays_yellow():
    raw = np.zeros((8, 8), np.uint8)
    raw[0::2, 0::2] = 255  # RGGB: red
    raw[0::2, 1::2] = 220
    raw[1::2, 0::2] = 220
    msg = SimpleNamespace(encoding='bayer_rggb8', height=8, width=8, step=8, data=raw.tobytes())
    actual = to_bgr(msg)
    np.testing.assert_array_equal(actual, cv2.cvtColor(raw, cv2.COLOR_BayerBG2BGR))
    assert tuple(actual[3, 3]) == (0, 220, 255)


def test_bad_image_stride():
    msg = SimpleNamespace(encoding='bgr8', height=1, width=2, step=2, data=b'xx')
    with pytest.raises(ValueError, match='stride'):
        to_bgr(msg)
