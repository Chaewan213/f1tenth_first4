"""Standalone adapter for the course car_model bundle (no camsim/torch dependency).

Matches HYU_AEL_3week ros2/waypoint_node.py and camsim.real/render:
undistort at full resolution -> INTER_AREA resize -> INTER_NEAREST IPM,
then BGR float32 / 255. Output coordinates are already rear-axle metres.
"""
from dataclasses import replace
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import yaml


BAYER_TO_BGR = {
    'bayer_rggb8': cv2.COLOR_BayerBG2BGR,
    'bayer_bggr8': cv2.COLOR_BayerRG2BGR,
    'bayer_gbrg8': cv2.COLOR_BayerGR2BGR,
    'bayer_grbg8': cv2.COLOR_BayerGB2BGR,
}


def to_bgr(msg, bridge=None):
    """Decode ROS Image with row padding; preserve course Bayer colour convention."""
    encoding = msg.encoding.lower()
    channels = 3 if encoding in ('bgr8', 'rgb8') else 1
    if encoding not in BAYER_TO_BGR and encoding not in ('bgr8', 'rgb8', 'mono8'):
        if bridge is None:
            raise ValueError(f'Unsupported image encoding: {msg.encoding}')
        return bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
    height, width, step = int(msg.height), int(msg.width), int(msg.step)
    if height <= 0 or width <= 0 or step < width * channels:
        raise ValueError('Invalid image dimensions or row stride')
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if buf.size != height * step:
        raise ValueError('Image data length does not match height * step')
    rows = buf.reshape(height, step)[:, :width * channels]
    if encoding in BAYER_TO_BGR:
        return cv2.cvtColor(rows, BAYER_TO_BGR[encoding])
    if encoding == 'mono8':
        return cv2.cvtColor(rows, cv2.COLOR_GRAY2BGR)
    img = rows.reshape(height, width, 3)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if encoding == 'rgb8' else img.copy()


class CarModelBackend:
    """car_model directory -> calibrated BEV -> one or more rear-axle waypoints."""

    def __init__(self, model_dir, device='cpu', engine_path=''):
        directory = Path(model_dir).expanduser()
        for name in ('model.onnx', 'checkpoint.json', 'H_i2g.npy', 'ost.yaml'):
            if not (directory / name).is_file():
                raise FileNotFoundError(directory / name)
        manifest = json.loads((directory / 'checkpoint.json').read_text(encoding='utf-8'))
        digest = hashlib.sha256()
        with (directory / 'model.onnx').open('rb') as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(block)
        if manifest.get('file') != 'model.onnx' or digest.hexdigest() != manifest.get('sha256'):
            raise ValueError('model.onnx SHA256 does not match checkpoint.json')
        self.config = manifest['config']
        bev = self.config['bev']
        self.resolution = float(bev['resolution_m'])
        self.x_range = np.asarray(bev['x_range_m'], dtype=float)
        self.y_range = np.asarray(bev['y_range_m'], dtype=float)
        if (not np.isfinite(self.resolution) or self.resolution <= 0 or
                self.x_range.shape != (2,) or self.y_range.shape != (2,) or
                not np.isfinite(self.x_range).all() or not np.isfinite(self.y_range).all() or
                np.any(np.diff(self.x_range) <= 0) or np.any(np.diff(self.y_range) <= 0)):
            raise ValueError('Invalid BEV ranges or resolution')
        self.height = int(round((self.x_range[1] - self.x_range[0]) / self.resolution))
        self.width = int(round((self.y_range[1] - self.y_range[0]) / self.resolution))
        self.floor = tuple(int(c) for c in self.config['lane']['color_floor'])
        camera = self.config['camera']
        self.camera_size = (int(camera['image_width']), int(camera['image_height']))
        self.norm_m = float(self.config['waypoints']['norm_m'])
        if not np.isfinite(self.norm_m) or self.norm_m <= 0:
            raise ValueError('norm_m must be positive and finite')
        calibration = yaml.safe_load((directory / 'ost.yaml').read_text(encoding='utf-8'))
        self.source_size = (int(calibration['image_width']), int(calibration['image_height']))
        K = np.asarray(calibration['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
        D = np.asarray(calibration['distortion_coefficients']['data'], dtype=np.float64)
        self.maps = cv2.initUndistortRectifyMap(K, D, None, K, self.source_size, cv2.CV_32FC1)
        H = np.load(directory / 'H_i2g.npy', allow_pickle=False)
        if H.shape != (3, 3) or not np.isfinite(H).all() or np.linalg.matrix_rank(H) != 3:
            raise ValueError('H_i2g.npy must be a finite invertible 3x3 matrix')
        ground_to_bev = np.array([
            [0.0, -1.0 / self.resolution, self.y_range[1] / self.resolution],
            [-1.0 / self.resolution, 0.0, self.x_range[1] / self.resolution],
            [0.0, 0.0, 1.0],
        ])
        self.image_to_bev = ground_to_bev @ H
        self.gpu_engine = None
        if engine_path:
            if device != 'tensorrt':
                raise ValueError('An engine_path requires model_device=tensorrt')
            from lane_planner.tensorrt_backend import TensorRTEngine
            self.gpu_engine = TensorRTEngine(engine_path)
            expected = (1, 3, self.height, self.width)
            if self.gpu_engine.input_shape != expected:
                self.gpu_engine.close()
                raise ValueError(f'Engine input does not match manifest BEV: {expected}')
            self.input_name = self.gpu_engine.input_name
            self.point_count = self.gpu_engine.output_shape[1] // 2
            self.provider = self.gpu_engine.provider
            return
        if device == 'tensorrt':
            raise ValueError('model_device=tensorrt requires model_engine_path')
        import onnxruntime as ort
        providers = ['CPUExecutionProvider']
        if device == 'cuda' and 'CUDAExecutionProvider' in ort.get_available_providers():
            providers.insert(0, 'CUDAExecutionProvider')
        elif device not in ('cpu', 'cuda'):
            raise ValueError('model_device must be cpu or cuda')
        self.session = ort.InferenceSession(str(directory / 'model.onnx'), providers=providers)
        self.provider = self.session.get_providers()[0]
        inputs = self.session.get_inputs()
        if len(inputs) != 1 or inputs[0].type != 'tensor(float)':
            raise ValueError('Model must have one float32 input')
        expected = [1, 3, self.height, self.width]
        if inputs[0].shape != expected:
            raise ValueError(f'Model input {inputs[0].shape} != manifest BEV {expected}')
        self.input_name = inputs[0].name
        outputs = self.session.get_outputs()
        if len(outputs) != 1:
            raise ValueError('Model must have one waypoint output')
        shape = outputs[0].shape
        if (len(shape) != 2 or shape[0] != 1 or not isinstance(shape[1], int) or
                shape[1] < 2 or shape[1] % 2 != 0):
            raise ValueError(f'Expected output (1, 2N), got {shape}')
        self.point_count = shape[1] // 2

    def bev(self, bgr):
        if bgr.dtype != np.uint8 or bgr.shape != (*self.source_size[::-1], 3):
            raise ValueError(f'Expected uint8 BGR image {self.source_size}, got {bgr.shape}')
        if abs(self.source_size[0] / self.source_size[1] -
               self.camera_size[0] / self.camera_size[1]) > 0.01:
            raise ValueError('Source and resized camera aspect ratios differ')
        undistorted = cv2.remap(bgr, *self.maps, interpolation=cv2.INTER_LINEAR)
        small = cv2.resize(undistorted, self.camera_size, interpolation=cv2.INTER_AREA)
        return cv2.warpPerspective(
            small, self.image_to_bev, (self.width, self.height), flags=cv2.INTER_NEAREST,
            borderMode=cv2.BORDER_CONSTANT, borderValue=self.floor)

    def predict(self, bev):
        if bev.dtype != np.uint8 or bev.shape != (self.height, self.width, 3):
            raise ValueError('BEV dimensions or dtype do not match model input')
        tensor = np.ascontiguousarray(bev.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        if self.gpu_engine is not None:
            out = self.gpu_engine.predict_tensor(tensor)
        else:
            out = np.asarray(self.session.run(None, {self.input_name: tensor})[0])
        if out.shape != (1, 2 * self.point_count) or not np.isfinite(out).all():
            raise ValueError('Invalid waypoint output')
        points = out[0].astype(float).reshape(-1, 2) * self.norm_m
        return [(float(x), float(y)) for x, y in points]

    def lane_params(self, params):
        """Use the same rear-axle-to-BEV coordinates for confidence and debug dots."""
        return replace(params, bev_width=self.width, bev_height=self.height,
                       m_per_px=self.resolution, origin_u=self.y_range[1] / self.resolution,
                       origin_v=self.x_range[1] / self.resolution)
