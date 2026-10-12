"""Turns raw sensor readings into facts the navigation code can use.

Measured floor_rgb values (colour sensor, average of 4x4 pixels):
    white floor  (140, 139, 139)      black floor (22, 22, 22)
    blue tile    (2, 2, 45)           green tile  (2, 55, 2)
    red transition tile (90, 2, 2)
"""

from config import DS_MAX


def floor_color(rgb):
    """Return 'white', 'black', 'blue', 'green' or 'red' for the floor under the front."""
    r, g, b = rgb
    # ---------------------------------------------------------------
    # TODO: YOUR COLOUR CLASSIFICATION HERE (use the measured values above)
    # ---------------------------------------------------------------
    return 'unknown'


def on_white_floor(readings):
    """True while the colour sensor sees the bright Section 1 floor."""
    # ---------------------------------------------------------------
    # TODO: YOUR FLOOR LOGIC HERE (e.g. brightness of readings.floor_rgb)
    # ---------------------------------------------------------------
    return True


def walls(readings):
    """Return (wall_front, wall_left, wall_right) booleans from the distance sensors."""
    # ---------------------------------------------------------------
    # TODO: YOUR WALL DETECTION THRESHOLDS HERE (readings are mm, DS_MAX = no wall)
    # front_left/front_right diagonals help catch off-centre obstacles and openings
    # ---------------------------------------------------------------
    return False, False, False
