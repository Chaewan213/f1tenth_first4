import sys
import time
import linecache
import numpy as np
import slam_gap_follow as m

original_stop = m.SlamGapFollow.stop
last_log = {}

def debug_stop(self):

    frame = sys._getframe(1)
    line = frame.f_lineno
    name = frame.f_code.co_name
    data = frame.f_locals

    key = (name, line)
    now = time.monotonic()

    if now - last_log.get(key, 0) > 2.0:

        last_log[key] = now

        print('\n===== STOP REASON =====')
        print('Function:', name)
        print('Line:', line)
        print('Mode:', self.mode)

        for n in range(max(1, line-6), line+2):
            print(n, linecache.getline(
                frame.f_code.co_filename, n
            ).rstrip())

        for key in ['pose', 'pp', 'steer']:
            if key in data:
                print(key, ':', data[key])

        if 'points' in data:
            points = data['points']
            print('LiDAR points:',
                  None if points is None
                  else len(points))

        if 'now' in data and 'stamp' in data:
            print('Scan age:',
                  (data['now']-data['stamp'])/1e9)

        if data.get('pose') is not None:
            pose = data['pose']
            distance = np.linalg.norm(
                self.wp - np.array(pose[:2]),
                axis=1
            )
            print('Nearest waypoint distance:',
                  distance.min())

        if sys.exc_info()[1] is not None:
            print('Exception:', sys.exc_info()[1])

        print('=======================', flush=True)

    original_stop(self)

m.SlamGapFollow.stop = debug_stop

m.main()
