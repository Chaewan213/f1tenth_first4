"""Compare CPU-only ORT thread settings. Does not modify ROS nodes or configs."""
import argparse
import gc
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', default=str(Path.home() / 'c2_onnx_check_20261205/car_model/model.onnx'))
    parser.add_argument('--image', default=str(Path.home() / 'c2_debug_bev.png'))
    parser.add_argument('--samples', type=int, default=20)
    parser.add_argument('--warmup', type=int, default=5)
    args = parser.parse_args()
    if args.samples < 1 or args.warmup < 0:
        parser.error('samples must be positive; warmup must be nonnegative')
    image = cv2.imdecode(np.fromfile(args.image, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape != (380, 300, 3):
        raise ValueError('Expected saved BEV image: 380 high x 300 wide, BGR')
    tensor = np.ascontiguousarray(image.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
    print('CPU inference only; excludes BEV conversion, HSV, ROS and bag playback.', flush=True)
    reference = None
    for threads, spinning in [(0, 1), (2, 0), (3, 0)]:
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        options.add_session_config_entry('session.intra_op.allow_spinning', str(spinning))
        options.add_session_config_entry('session.inter_op.allow_spinning', str(spinning))
        session = ort.InferenceSession(args.model, sess_options=options, providers=['CPUExecutionProvider'])
        name = session.get_inputs()[0].name
        if session.get_inputs()[0].shape != [1, 3, 380, 300]:
            raise ValueError('Unexpected model input shape')
        for _ in range(args.warmup):
            session.run(None, {name: tensor})
        timings = []
        for _ in range(args.samples):
            start = time.perf_counter()
            output = session.run(None, {name: tensor})[0]
            timings.append((time.perf_counter() - start) * 1000)
        if not np.isfinite(output).all():
            raise ValueError('Nonfinite output')
        if reference is None:
            reference = output.copy()
        np.testing.assert_allclose(output, reference, rtol=1e-4, atol=1e-4)
        print(f'threads={threads} spin={spinning}: mean={np.mean(timings):.1f}ms '
              f'p95={np.percentile(timings, 95):.1f}ms output_equal=YES', flush=True)
        del session
        gc.collect()


if __name__ == '__main__':
    main()
