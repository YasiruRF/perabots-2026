"""Forward-camera floor analysis, projecting pixels onto the floor plane (pinhole model, level camera).

mode 'floor' (Section 1: white floor, black cubes/walls, red tiles): every 3rd column is scanned from
the bottom row up. The first dark pixel is the base of an obstacle; red pixels are red floor.
mode 'maze'  (Section 2: black floor, white walls): the same scan finds blue/green tiles and red floor,
and stops at the first bright (wall) pixel.

Range accuracy drops with distance (row quantisation: about d^2/8.7 m), so far results are hints:
the permanent map comes from the distance beams only.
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
DARK_MAX = 38                 # all channels below this = black cube/wall (Section 1); lit black reads ~22,
                              # shadowed white floor stays well above this
WALL_MIN = 55                 # all channels above this = wall (Section 2)
INSPECT_RANGE = 0.5           # m, floor closer than this counts as inspected (colour reliably seen)
INSPECT_STEP = 0.02           # m between inspected sample points along a column


def range_error(d):
    """Half-pixel ground-range uncertainty (m) at forward distance d."""
    return d * d / (2 * CAM_HEIGHT * F)


def _is_red(r, g, b):
    return r > 60 and r > 2.5 * g and r > 2.5 * b


def _tile(r, g, b):
    if g > 25 and g > 2 * r and g > 2 * b:
        return 'green'
    if b > 20 and b > 2 * r and b > 2 * g:
        return 'blue'
    return None


def _dark_above(img, u, v):
    """A real obstacle is a tall dark patch: the pixel above must be dark too (ignores 1-px artefacts)."""
    if v <= 0:
        return True
    i = 4 * ((v - 1) * CAM_W + u)
    return max(img[i], img[i + 1], img[i + 2]) < DARK_MAX


def process(img, x, y, theta, mode='floor'):
    """Return (obstacle_points, cleared_points, red_points, marks, tiles) in the SLAM frame.

    obstacle_points: [(x, y)] bases of dark objects (mode 'floor')
    cleared_points:  [(x, y)] floor seen: mode 'floor' = bare floor (forget stale obstacles),
                     mode 'maze' = floor whose colour was inspected
    red_points:      [(x, y, d)] red floor, d = forward distance from the camera
    marks:           [(u, v, kind)] detection pixels for the viewer: 'o' obstacle, 'r' red, 'b'/'g' tile
    tiles:           [(x, y, d, 'blue'|'green')] nearest tile pixel per column (mode 'maze')
    """
    if not img:
        return [], [], [], [], []
    c, s = math.cos(theta), math.sin(theta)
    obstacles, cleared, red, marks, tiles = [], [], [], [], []

    def world(d, lat):
        px, py = CAM_X + d, d * lat
        return x + px * c - py * s, y + px * s + py * c

    for u in range(1, CAM_W, COL_STEP):
        lat = (CX - u - 0.5) / F              # tan(bearing), +ve = left
        hit_d = hit_v = red_d = red_v = tile_d = tile_v = tile_c = wall_d = None
        for v in range(CAM_H - 1, ROW_MIN - 1, -1):
            i = 4 * (v * CAM_W + u)
            b, g, r = img[i], img[i + 1], img[i + 2]
            d = CAM_HEIGHT * F / (v + 0.5 - CY)
            if d > RED_RANGE:
                break
            if mode == 'floor':
                if max(r, g, b) < DARK_MAX and _dark_above(img, u, v):
                    edge = CAM_HEIGHT * F / (v + 1 - CY)      # lower edge of the dark pixel
                    if edge <= OBSTACLE_RANGE:
                        hit_d, hit_v = edge, v
                    break
            else:
                col = _tile(r, g, b)
                if col and tile_d is None:
                    tile_d, tile_v, tile_c = d, v, col
                elif not col and not _is_red(r, g, b) and min(r, g, b) > WALL_MIN:
                    wall_d = CAM_HEIGHT * F / (v + 1 - CY)     # wall base
                    break                                      # reached a wall
            if red_d is None and _is_red(r, g, b):
                red_d, red_v = d, v
        if hit_d is not None:
            obstacles.append(world(hit_d, lat))
            marks.append((u, hit_v, 'o'))
        if red_d is not None:
            red.append(world(red_d, lat) + (red_d,))
            marks.append((u, red_v, 'r'))
        if tile_d is not None:
            tiles.append(world(tile_d, lat) + (tile_d, tile_c))
            marks.append((u, tile_v, tile_c[0]))
        if mode == 'floor':
            d = 0.1
            end = hit_d if hit_d is not None else OBSTACLE_RANGE
            while d < end - CLEAR_STEP:
                cleared.append(world(d, lat))
                d += CLEAR_STEP
        else:                                         # floor whose colour we have now seen
            d = 0.12
            end = min(wall_d - 0.02 if wall_d is not None else INSPECT_RANGE, INSPECT_RANGE)
            while d < end:
                cleared.append(world(d, lat))
                d += INSPECT_STEP
    return obstacles, cleared, red, marks, tiles
