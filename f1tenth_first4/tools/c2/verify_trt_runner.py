"""Real Jetson GPU runner preflight. No ROS publishing or vehicle commands."""
import gc
import json
from pathlib import Path
import time

import numpy as np


def main():
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from lane_planner.car_model_backend import CarModelBackend, to_bgr

    model_dir = Path.home() / 'c2_onnx_check_20261205/car_model'
    engine_path = Path.home() / 'c2_onnx_check_20261205/engines/model_fp32.engine'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(Path.home() / 'lane_track_forward_20261202_223503'),
                                        storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    msg = None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/flir_camera/image_raw':
            msg = deserialize_message(data, Image)
            break
    del reader
    if msg is None:
        raise ValueError('Camera frame not found')
    cpu = CarModelBackend(model_dir)
    bev = cpu.bev(to_bgr(msg))
    expected = np.asarray(cpu.predict(bev))
    del cpu
    gc.collect()
    gpu = CarModelBackend(model_dir, 'tensorrt', str(engine_path))
    try:
        for _ in range(5):
            gpu.predict(bev)
        timings = []
        for _ in range(20):
            start = time.perf_counter()
            actual = np.asarray(gpu.predict(bev))
            timings.append((time.perf_counter() - start) * 1000)
        difference = float(np.max(np.abs(expected - actual)))
        passed = expected.shape == actual.shape and difference <= 0.001
        print('Provider:', gpu.provider, flush=True)
        print('CPU points:', expected.tolist(), flush=True)
        print('GPU runner points:', actual.tolist(), flush=True)
        print(f'Coordinate max difference: {difference:.8f} m; within 1 mm: {passed}', flush=True)
        print(f'GPU Python runner mean={np.mean(timings):.2f}ms p95={np.percentile(timings, 95):.2f}ms', flush=True)
        report = {'provider': gpu.provider, 'cpu_points_m': expected.tolist(),
                  'gpu_points_m': actual.tolist(), 'max_difference_m': difference,
                  'within_1mm': passed, 'mean_ms': float(np.mean(timings)),
                  'p95_ms': float(np.percentile(timings, 95)),
                  'scope': 'One real bag frame; direct Python runner; no ROS throughput test'}
        path = Path.home() / 'c2_trt_python_verification.json'
        path.write_text(json.dumps(report, indent=2), encoding='utf-8')
        print('Report:', path, flush=True)
        if not passed:
            raise SystemExit('STOP: GPU Python runner coordinate check failed')
        print('PASS: Python GPU runner ready for isolated ROS test', flush=True)
    finally:
        gpu.gpu_engine.close()


if __name__ == '__main__':
    main()
