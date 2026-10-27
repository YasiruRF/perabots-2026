"""Turns the colour-sensor reading into a floor colour.

Measured floor_rgb values (colour sensor, average of 4x4 pixels):
    white floor  (140, 139, 139)      black floor (22, 22, 22)
    blue tile    (2, 2, 45)           green tile  (2, 55, 2)
    red transition tile (90, 2, 2)
"""

from config import CAM_W, CAM_H


def floor_color(rgb):
    """Return 'white', 'black', 'blue', 'green' or 'red' for the floor under the front."""
    r, g, b = rgb
    hi, lo = max(rgb), min(rgb)
    if lo > 90:
        return 'white'
    if r > 40 and r > 3 * g and r > 3 * b:
        return 'red'
    if g > 25 and g > 2 * r and g > 2 * b:
        return 'green'
    if b > 20 and b > 2 * r and b > 2 * g:
        return 'blue'
    if hi < 60:
        return 'black'
    return 'unknown'    # in between (e.g. sensor straddling a tile edge)


def on_maze_floor(img):
    """True when the ground just ahead of the camera is dark (Section 2's black floor), False on Section 1's white floor."""
    if not img:
        return False
    total = n = 0
    for v in range(CAM_H - 12, CAM_H - 2):
        for u in range(CAM_W // 2 - 10, CAM_W // 2 + 10):
            i = 4 * (v * CAM_W + u)
            total += img[i] + img[i + 1] + img[i + 2]
            n += 3
    return total / n < 80
