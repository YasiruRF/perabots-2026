"""Turns the colour-sensor reading into a floor colour.

Measured floor_rgb values (colour sensor, average of 4x4 pixels):
    white floor  (140, 139, 139)      black floor (22, 22, 22)
    blue tile    (2, 2, 45)           green tile  (2, 55, 2)
    red transition tile (90, 2, 2)
"""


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
