import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from PIL import Image
from scipy.ndimage import (
    distance_transform_edt,
    gaussian_filter,
    map_coordinates
)

# ======================================
# 1. PARAMETERS
# ======================================

CAR_WIDTH = 0.29
SAFETY_MARGIN = 0.10

MIN_CLEARANCE = CAR_WIDTH / 2 + SAFETY_MARGIN
TARGET_CLEARANCE = 0.30

MAX_SHIFT = 0.45
POINT_INTERVAL = 0.05
ITERATIONS = 300

# ======================================
# 2. LOAD MAP
# ======================================

with open('maps/track.yaml') as f:
    config = yaml.safe_load(f)

img = np.array(
    Image.open('maps/track.pgm').convert('L')
)

res = config['resolution']
ox, oy, yaw = config['origin']

if abs(yaw) > 1e-6:
    raise ValueError('Rotated map not supported')

h, w = img.shape

if config.get('negate', 0):
    occupancy = img / 255.0
else:
    occupancy = (255.0 - img) / 255.0

# Unknown space is also treated as blocked
free = occupancy < config['free_thresh']

# Distance from walls and unknown space
field = distance_transform_edt(
    np.pad(free, 1, constant_values=False)
)[1:-1, 1:-1] * res

# Conservative correction for grid resolution
field = np.maximum(
    field - res * np.sqrt(2),
    0.0
)

smooth_field = gaussian_filter(field, 1.0)

gy, gx = np.gradient(smooth_field, res)

# ======================================
# 3. COORDINATE CONVERSION
# ======================================

def sample(data, points):

    col = (points[:, 0] - ox) / res - 0.5
    row = h - 0.5 - (points[:, 1] - oy) / res

    return map_coordinates(
        data,
        [row, col],
        order=1,
        mode='constant',
        cval=0.0
    )


def clearance(points):
    return sample(field, points)


# ======================================
# 4. CLOSED PATH RESAMPLING
# ======================================

def resample(points, interval):

    closed = np.vstack([points, points[0]])

    lengths = np.linalg.norm(
        np.diff(closed, axis=0),
        axis=1
    )

    s = np.r_[0, np.cumsum(lengths)]

    keep = np.r_[True, np.diff(s) > 1e-8]

    s = s[keep]
    closed = closed[keep]

    if s[-1] <= interval:
        raise ValueError('Path too short')

    n = int(np.ceil(s[-1] / interval))

    target = np.linspace(
        0, s[-1], n, endpoint=False
    )

    x = np.interp(target, s, closed[:, 0])
    y = np.interp(target, s, closed[:, 1])

    return np.column_stack([x, y])


# ======================================
# 5. LOAD ORIGINAL WAYPOINTS
# ======================================

original = np.loadtxt(
    'waypoints.csv',
    delimiter=',',
    ndmin=2
)

if (
    len(original) < 5
    or original.shape[1] != 2
    or not np.all(np.isfinite(original))
):
    raise ValueError('Invalid waypoint file')

gap = np.linalg.norm(original[0] - original[-1])

if gap > 0.8:
    raise ValueError(
        'Start-end gap too large: inspect manually'
    )

reference = resample(
    original, POINT_INTERVAL
)

points = reference.copy()

# ======================================
# 6. WAYPOINT OPTIMIZATION
# ======================================

for iteration in range(ITERATIONS):

    distance = clearance(points)

    # Direction away from obstacles
    dx = sample(gx, points)
    dy = -sample(gy, points)

    direction = np.column_stack([dx, dy])

    norm = np.linalg.norm(
        direction, axis=1
    )

    direction /= np.maximum(
        norm[:, None], 1e-8
    )

    # Push unsafe waypoints away from walls
    deficit = np.maximum(
        TARGET_CLEARANCE - distance,
        0.0
    )

    push = (
        0.45 * deficit[:, None] * direction
    )

    # Smooth the path, including loop connection
    previous = np.roll(points, 1, axis=0)
    following = np.roll(points, -1, axis=0)

    smooth = (
        (previous + following) / 2
        - points
    )

    # Preserve the original driving route
    restore = reference - points

    movement = (
        push
        + 0.25 * smooth
        + 0.015 * restore
    )

    # Limit each optimization step
    step = np.linalg.norm(
        movement, axis=1
    )

    movement *= np.minimum(
        1.0,
        0.03 / np.maximum(step, 1e-8)
    )[:, None]

    points += movement

    # Limit total displacement
    displacement = points - reference

    magnitude = np.linalg.norm(
        displacement, axis=1
    )

    displacement *= np.minimum(
        1.0,
        MAX_SHIFT / np.maximum(magnitude, 1e-8)
    )[:, None]

    points = reference + displacement

optimized = resample(
    points, POINT_INTERVAL
)

# ======================================
# 7. DENSE PATH VALIDATION
# ======================================

before_dense = resample(original, 0.01)
after_dense = resample(optimized, 0.01)

before_dist = clearance(before_dense)
after_dist = clearance(after_dense)

unsafe = after_dense[
    after_dist < MIN_CLEARANCE
]

passed = len(unsafe) == 0

# Always preserve a candidate for inspection
np.savetxt(
    'waypoints_candidate.csv',
    optimized,
    delimiter=',',
    fmt='%.6f'
)

# Save final path only if clearance check passes
if passed:
    np.savetxt(
        'waypoints_safe.csv',
        optimized,
        delimiter=',',
        fmt='%.6f'
    )

# ======================================
# 8. VISUALIZATION
# ======================================

plt.figure(figsize=(10, 10))

plt.imshow(
    img,
    cmap='gray',
    extent=[
        ox, ox + w * res,
        oy, oy + h * res
    ]
)

old_loop = np.vstack([
    original, original[0]
])

new_loop = np.vstack([
    optimized, optimized[0]
])

plt.plot(
    old_loop[:, 0], old_loop[:, 1],
    'r--',
    linewidth=1.2,
    label='Original'
)

plt.plot(
    new_loop[:, 0], new_loop[:, 1],
    color='limegreen',
    linewidth=1.8,
    label='Optimized'
)

if len(unsafe):
    plt.scatter(
        unsafe[:, 0], unsafe[:, 1],
        c='orange',
        s=12,
        label='Insufficient clearance'
    )

plt.scatter(
    *optimized[0],
    c='blue',
    s=60,
    label='Start'
)

plt.xlabel('X [m]')
plt.ylabel('Y [m]')
plt.title('Waypoint Optimization')
plt.axis('equal')
plt.legend()
plt.tight_layout()

plt.savefig(
    'waypoint_optimized.png',
    dpi=200
)

# ======================================
# 9. REPORT
# ======================================

print()
print('===== Optimization Result =====')

print('Original waypoints:', len(original))
print('Optimized waypoints:', len(optimized))

print(
    'Required clearance:',
    round(MIN_CLEARANCE, 3), 'm'
)

print(
    'Before min clearance:',
    round(before_dist.min(), 3), 'm'
)

print(
    'After min clearance:',
    round(after_dist.min(), 3), 'm'
)

print(
    'Original start-end gap:',
    round(gap, 3), 'm'
)

print(
    'Unsafe samples:',
    len(unsafe)
)

if passed:
    print('Clearance check: PASS')
    print('Saved: waypoints_safe.csv')
else:
    print('Clearance check: FAIL')
    print('Inspect waypoints_candidate.csv')
    print('waypoints_safe.csv not updated')

print('Saved: waypoint_optimized.png')
