"""Forward-camera floor analysis for Section 1 (white floor, black cubes/walls, red tiles).

Every 3rd image column is scanned from the bottom row upwards, projecting pixels onto the floor
plane (pinhole model, camera looks level). The first dark pixel is the base of an obstacle; red
pixels are red floor. Range accuracy drops with distance (row quantisation: about d^2/8.7 m),
so results are used as soft hints: the permanent map comes from the distance beams only.
"""

import math

from config import CAM_W, CAM_H, CAM_FOV, CAM_X, CAM_HEIGHT

F = (CAM_W / 2) / math.tan(CAM_FOV / 2)     # focal length in pixels
CX, CY = CAM_W / 2, CAM_H / 2
COL_STEP = 3
ROW_MIN = int(CY) + 3         # rows closer to the horizon are too imprecise (>1.4 m)
OBSTACLE_RANGE = 0.9          # m ahead of the camera, obstacles beyond are ignored
RED_RANGE = 1.4
CLEAR_STEP = 0.06             # m between cells cleared along a column that sees bare floor
DARK_MAX = 50                 # all channels below this = black cube/wall


def range_error(d):
    """Half-pixel ground-range uncertainty (m) at forward distance d."""
    return d * d / (2 * CAM_HEIGHT * F)


def process(img, x, y, theta):
    """Return (obstacle_points, cleared_points, red_points, marks) in the SLAM frame.

    obstacle_points: [(x, y)] bases of dark objects
    cleared_points:  [(x, y)] points seen as bare floor (to forget stale obstacles)
    red_points:      [(x, y, d)] red floor, d = forward distance from the camera
    marks:           [(u, v, 'o'|'r')] image pixels of the detections (for the viewer overlay)
    """
    if not img:
        return [], [], [], []
    c, s = math.cos(theta), math.sin(theta)
    obstacles, cleared, red, marks = [], [], [], []

    def world(d, lat):
        px, py = CAM_X + d, d * lat
        return x + px * c - py * s, y + px * s + py * c

    for u in range(1, CAM_W, COL_STEP):
        lat = (CX - u - 0.5) / F              # tan(bearing), +ve = left
        hit_d, red_here, hit_v, red_v = None, None, None, None
        for v in range(CAM_H - 1, ROW_MIN - 1, -1):
            i = 4 * (v * CAM_W + u)
            b, g, r = img[i], img[i + 1], img[i + 2]
            d = CAM_HEIGHT * F / (v + 0.5 - CY)
            if d > RED_RANGE:
                break
            if max(r, g, b) < DARK_MAX:
                edge = CAM_HEIGHT * F / (v + 1 - CY)      # lower edge of the dark pixel
                if edge <= OBSTACLE_RANGE:
                    hit_d, hit_v = edge, v
                break
            if red_here is None and r > 60 and r > 2.5 * g and r > 2.5 * b:
                red_here, red_v = d, v
        if hit_d is not None:
            obstacles.append(world(hit_d, lat))
            marks.append((u, hit_v, 'o'))
        if red_here is not None:
            red.append(world(red_here, lat) + (red_here,))
            marks.append((u, red_v, 'r'))
        d = 0.1
        end = hit_d if hit_d is not None else OBSTACLE_RANGE
        while d < end - CLEAR_STEP:
            cleared.append(world(d, lat))
            d += CLEAR_STEP
    return obstacles, cleared, red, marks
