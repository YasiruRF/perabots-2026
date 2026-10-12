"""Constants shared by all controller modules. Tune values here."""

TIME_STEP = 64          # ms per control step
MAX_SPEED = 6.0         # rad/s, wheel motor velocity limit used by the controller

# Robot geometry (from TwoWheelRobot.proto - locked by the rulebook)
WHEEL_RADIUS = 0.02     # m
AXLE_LENGTH = 0.064     # m, distance between the two wheels

# Maze geometry (rulebook 4.3)
CELL_SIZE = 0.25        # m, wall centreline to wall centreline

# Sensor ranges (see lookupTable values in TwoWheelRobot.proto)
DS_MAX = 500            # ds_front/left/right read 0-500 mm, 500 = nothing in range
IR_WHITE = 600          # ir_left/right over the white Section 1 floor
IR_DARK = 0             # ir_left/right over black floor AND blue/green tiles
