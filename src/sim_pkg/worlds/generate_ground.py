"""Generate Gazebo elevation samples in metres for a 100 m square test track."""
from pathlib import Path

import numpy as np
from PIL import Image

MAX_HEIGHT = 1.5  # metres, matches ground_height in car.sdf.xacro
axis = np.linspace(-50, 50, 2048)
x, y = axis[None, :], axis[::-1, None]
height = np.zeros((2048, 2048))


def taper(distance, flat, edge):
    """Full height through flat, then a linear falloff to zero at edge."""
    return np.clip((edge - np.abs(distance)) / (edge - flat), 0, 1)


def bump(distance, radius):
    return 0.5 + 0.5 * np.cos(np.pi * np.clip(distance / radius, -1, 1))


# Straight ahead: three rounded speed humps, then a 15% climb and descent.
lane = taper(y, 3, 5)
for center, peak in [(9, 0.10), (14, 0.15), (19, 0.20)]:
    height += peak * bump(x - center, 0.8) * lane
height += MAX_HEIGHT * taper(x - 34, 2, 12) * taper(y, 3, 9)

# Behind the car: alternating left/right wheel bumps, then a washboard.
for i in range(6):
    height += 0.30 * bump(x + 10 + 3*i, 1.4) * bump(y - (-1)**i * 1.4, 1.4)
for center in range(30, 44, 2):
    height += 0.12 * bump(x + center, 0.85) * lane

# Parallel lanes at y = +/-20 m: cross slope and rolling road.
height += 1.2 * np.clip((y - 16) / 8, 0, 1) * taper(y - 20, 4, 9) * taper(x, 17, 25)
for center in range(-20, 21, 8):
    height += 0.55 * bump(x - center, 4) * taper(y + 20, 3, 6)

assert height.min() == 0 and height.max() == MAX_HEIGHT
assert not height[900:1148, 900:1148].any()
samples = np.rint(height * (255 / MAX_HEIGHT)).astype(np.uint8)
Image.fromarray(samples).save(Path(__file__).with_name('ground.png'))
