"""Compare CPU ONNX vs TensorRT on the SAME real bag-frame tensor.

Uses TensorRT 10.3 trtexec loadInputs/exportOutput. Publishes no ROS topics.
"""
import argparse
from datetime import datetime
import gc
import json
from pathlib import Path
import re
import subprocess
import time

import numpy as np


def parse_metrics(log):
    result = {}
    for label in ('Latency', 'GPU Compute Time', 'H2D Latency', 'D2H Latency'):
        match = re.search(r'\[I\]\s+' + re.escape(label) + r':[^\n]*?mean = ([0-9.eE+\-]+) ms', log)
        if match:
            result[label + '_mean_ms'] = float(match.group(1))
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', default=str(Path.home() / 'lane_track_forward_20261202_223503'))
    parser.add_argument('--model-dir', default=str(Path.home() / 'c2_onnx_check_20261205/car_model'))
    parser.add_argument('--engine', default=str(Path.home() / 'c2_onnx_check_20261205/engines/model_fp32.engine'))
    parser.add_argument('--trtexec', default='/usr/src/tensorrt/bin/trtexec')
    args = parser.parse_args()
    for filename in (args.engine, args.trtexec):
        if not Path(filename).is_file():
            raise FileNotFoundError(filename)
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from lane_planner.car_model_backend import CarModelBackend, to_bgr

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
        raise ValueError('Camera image not found in bag')
    model = CarModelBackend(args.model_dir, device='cpu')
    bev = model.bev(to_bgr(message))
    tensor = np.ascontiguousarray(bev.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
    name = model.input_name
    norm_m = model.norm_m
    print('CPU: warming up, then 20 inference samples ...', flush=True)
    for _ in range(5):
        model.session.run(None, {name: tensor})
    timings = []
    for _ in range(20):
        start = time.perf_counter()
        cpu_raw = model.session.run(None, {name: tensor})[0]
        timings.append((time.perf_counter() - start) * 1000)
    cpu = np.asarray(cpu_raw, dtype=float).reshape(-1, 2) * norm_m
    # Release the idle CPU ORT thread pool before measuring GPU performance.
    del model
    gc.collect()

    outdir = Path.home() / ('c2_trt_compare_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    outdir.mkdir()
    input_path = outdir / 'bev_float32.bin'
    tensor.tofile(input_path)
    output_path = outdir / 'gpu_output.json'
    log_path = outdir / 'trtexec.log'
    command = [args.trtexec, '--loadEngine=' + args.engine,
               '--loadInputs=' + name + ':' + str(input_path),
               '--warmUp=500', '--duration=3', '--iterations=20', '--infStreams=1',
               '--exportOutput=' + str(output_path)]
    print('GPU: running trtexec with the identical saved input ...', flush=True)
    with log_path.open('w', encoding='utf-8') as stream:
        completed = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT)
    log = log_path.read_text(encoding='utf-8', errors='replace')
    if completed.returncode != 0 or not output_path.is_file():
        print('\n'.join(log.splitlines()[-25:]), flush=True)
        raise RuntimeError('trtexec failed; full log: ' + str(log_path))
    output = json.loads(output_path.read_text(encoding='utf-8'))
    if len(output) != 1:
        raise ValueError('Expected one waypoint output tensor')
    gpu = np.asarray(output[0]['values'], dtype=float).reshape(-1, 2) * norm_m
    if gpu.shape != cpu.shape or not np.isfinite(gpu).all() or not np.isfinite(cpu).all():
        raise ValueError('Invalid output shape or nonfinite coordinates')
    error = float(np.max(np.abs(cpu - gpu)))
    metrics = parse_metrics(log)
    result = {'scope': 'one real bag frame, inference-only comparison',
              'cpu_mean_ms': float(np.mean(timings)), 'cpu_p95_ms': float(np.percentile(timings, 95)),
              'cpu_points_m': cpu.tolist(), 'gpu_points_m': gpu.tolist(),
              'max_coordinate_difference_m': error, 'within_1mm': error <= 0.001,
              'gpu_metrics': metrics, 'engine': args.engine,
              'image_stamp': {'sec': message.header.stamp.sec, 'nanosec': message.header.stamp.nanosec}}
    (outdir / 'comparison.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print('CPU points [m]:', cpu.tolist(), flush=True)
    print('GPU points [m]:', gpu.tolist(), flush=True)
    print(f'Max coordinate difference: {error:.8f} m; within 1 mm: {error <= 0.001}', flush=True)
    print(f'CPU ONNX session: mean={np.mean(timings):.2f} ms, p95={np.percentile(timings, 95):.2f} ms', flush=True)
    for label, value in metrics.items():
        print(f'GPU {label}: {value:.3f}', flush=True)
    if not metrics:
        print('Timing summary not parsed. Inspect trtexec.log.', flush=True)
    print('Evidence directory:', outdir, flush=True)
    print('This is one-frame numerical agreement, NOT track accuracy or ROS pipeline FPS.', flush=True)
    if error > 0.001:
        raise SystemExit('STOP: coordinate mismatch exceeds 1 mm. Do not switch the ROS backend yet.')


if __name__ == '__main__':
    main()
