import time
import numpy as np
import slam_gap_follow as m

original_gap = m.SlamGapFollow.gap_follow
last_log = 0.0

def check_gap(self, points, pp):
    global last_log

    result = original_gap(self, points, pp)
    now = time.monotonic()

    if result is None and now-last_log > 2.0:
        last_log = now

        candidates = np.linspace(
            -m.MAX_STEER, m.MAX_STEER, 41
        )

        print('\n===== GAP CHECK =====')

        for distance in [0.0, 0.25, 0.35, 0.45, 0.65]:
            count = sum(
                self.path_free(points, s, distance)
                for s in candidates
            )

            print(
                f'Distance {distance:.2f} m: '
                f'{count}/41 available'
            )

        print('=====================', flush=True)

    return result

m.SlamGapFollow.gap_follow = check_gap

import test_lidar_filter
