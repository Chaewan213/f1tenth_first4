"""Profile one real bag frame without publishing ROS topics or modifying settings."""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np


def measure_frame(model, params, message):
    from lane_planner.car_model_backend import to_bgr
    from lane_planner import lane_core

    times = {}
    start = time.perf_counter()
    image = to_bgr(message)
    t = time.perf_counter()
    times['Bayer_decode'] = (t - start) * 1000
    undistorted = cv2.remap(image, *model.maps, interpolation=cv2.INTER_LINEAR)
    end = time.perf_counter()
    times['Undistort_full'] = (end - t) * 1000
    t = end
    small = cv2.resize(undistorted, model.camera_size, interpolation=cv2.INTER_AREA)
    bev = cv2.warpPerspective(small, model.image_to_bev, (model.width, model.height),
                              flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
                              borderValue=model.floor)
    end = time.perf_counter()
    times['Resize_and_IPM'] = (end - t) * 1000
    t = end
    confidence = lane_core.lane_visibility(bev, params)
    end = time.perf_counter()
    times['HSV_confidence'] = (end - t) * 1000
    t = end
    points = model.predict(bev)
    end = time.perf_counter()
    times['ONNX_predict'] = (end - t) * 1000
    t = end
    debug = bev.copy()
    for x, y in points:
        u, v = lane_core.vehicle_to_bev(np.array([x]), np.array([y]), params)
        cv2.circle(debug, (int(u[0]), int(v[0])), 3, (0, 0, 255), -1)
    end = time.perf_counter()
    times['Debug_draw'] = (end - t) * 1000
    times['TOTAL_compute'] = (end - start) * 1000
    return times, confidence, points


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', default=str(Path.home() / 'lane_track_forward_20261202_223503'))
    parser.add_argument('--model-dir', default=str(Path.home() / 'c2_onnx_check_20261205/car_model'))
    parser.add_argument('--samples', type=int, default=15)
    args = parser.parse_args()
    if args.samples < 1:
        parser.error('samples must be positive')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from lane_planner.car_model_backend import CarModelBackend
    from lane_planner.lane_core import LaneParams

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    message = None
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == '/flir_camera/image_raw':
            message = deserialize_message(data, Image)
            break
    del reader
    if message is None:
        raise ValueError('Camera topic not found in bag')
    model = CarModelBackend(args.model_dir, device='cpu')
    params = model.lane_params(LaneParams(hsv_low=(18, 50, 60), hsv_high=(36, 255, 255),
                                        window_margin=20, lane_width_m=0.8))
    print(f'Frame: {message.width}x{message.height} {message.encoding}; CPU default threads', flush=True)
    print('Repeated same frame. No bag playback, ROS publishing, DDS or disk-output time included.', flush=True)
    for _ in range(3):
        measure_frame(model, params, message)
    rows = []
    for _ in range(args.samples):
        times, confidence, points = measure_frame(model, params, message)
        rows.append(times)
    for key in rows[0]:
        values = [row[key] for row in rows]
        print(f'{key:20s} mean={np.mean(values):7.1f}ms p95={np.percentile(values, 95):7.1f}ms', flush=True)
    print(f'Last frame: confidence={confidence:.3f}, points={points}', flush=True)


if __name__ == '__main__':
    main()
