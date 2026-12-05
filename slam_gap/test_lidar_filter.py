import sys
import time
import copy
import numpy as np
from array import array

import slam_gap_follow as m

original = m.SlamGapFollow.scan_points
last_log = 0.0

def filtered_scan(self, msg):

    global last_log

    raw = np.asarray(
        msg.ranges, dtype=float
    ).copy()

    near_sensor = (
        np.isfinite(raw)
        & (raw > 0)
        & (raw < 0.04)
    )

    invalid = (
        np.isnan(raw)
        | (raw == 0)
        | near_sensor
    )

    # Offline diagnostic only
    raw[invalid] = np.inf

    test_msg = copy.copy(msg)
    test_msg.ranges = array('f', raw.tolist())

    points = original(self, test_msg)

    # Self-detection mask (offline test only)
    if points is not None:

        x = points[:, 0]
        y = points[:, 1]

        body_a = (
            (x >= 0.130)
            & (x <= 0.175)
            & (y >= -0.105)
            & (y <= -0.070)
        )

        body_b = (
            (x >= 0.235)
            & (x <= 0.260)
            & (y >= -0.055)
            & (y <= -0.025)
        )

        points = points[~(body_a | body_b)]

    now = time.monotonic()

    if now - last_log > 2.0:

        last_log = now

        print('\n===== LIDAR CHECK =====')
        print('Filtered points:', invalid.sum())
        print('Near sensor hits:', near_sensor.sum())

        if points is not None:

            inside = (
                (points[:, 0] >= -0.20)
                & (points[:, 0] <= 0.50)
                & (np.abs(points[:, 1]) <= 0.245)
            )

            print('Points inside:', inside.sum())
            print('Inside coordinates:')
            print(points[inside])

        print('=======================', flush=True)

    return points

m.SlamGapFollow.scan_points = filtered_scan

sys.argv = [
    sys.argv[0],
    '--ros-args',
    '-p', 'use_sim_time:=true',
    '-p', 'drive_topic:=/slam_gap_test_drive'
]

import debug_slam_gap
