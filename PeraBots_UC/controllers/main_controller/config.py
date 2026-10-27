"""Constants shared by all controller modules. Tune values here."""

TIME_STEP = 64          # ms per control step
MAX_SPEED = 9.0         # rad/s, wheel motor velocity limit used by the controller

# Robot geometry (from TwoWheelRobot.proto - locked by the rulebook)
WHEEL_RADIUS = 0.02     # m
AXLE_LENGTH = 0.064     # m, distance between the two wheels

# Maze geometry (rulebook 4.3)
CELL_SIZE = 0.25        # m, wall centreline to wall centreline

# Sensor ranges (see lookupTable values in TwoWheelRobot.proto)
DS_MAX = 500            # all ds_* sensors read 0-500 mm, 500 = nothing in range

# --- SLAM / navigation ---
GRID_RES = 0.025        # m, occupancy-grid cell size
ROBOT_RADIUS = 0.065    # m, swept radius around the wheel axle (used to inflate obstacles)
NEAR_RADIUS = 0.10      # m, soft keep-away band around obstacles (path cost only)
V_MAX = 0.15            # m/s, forward speed limit of the path follower

# Distance-sensor poses relative to the wheel axle (axle is 0.015 m ahead of the robot origin):
# (Readings field, x forward, y left, mounting angle), from TwoWheelRobot.proto
SENSOR_POSES = (
    ('front',       0.026,  0.0,    0.0),
    ('left',        0.015,  0.026,  1.5708),
    ('right',       0.015, -0.026, -1.5708),
    ('front_left',  0.026,  0.02,   0.7854),
    ('front_right', 0.026, -0.02,  -0.7854),
)
COLOR_SENSOR_X = 0.02   # m, colour sensor sample point ahead of the wheel axle

START_ZONE_CLEAR = 0.40  # m from the start pose before a red tile counts as the transition zone
TILE_MERGE_DIST = 0.15   # m, colour readings closer than this are the same tile

# --- Forward camera (TwoWheelRobot.proto: 100x100, fov 1.047, 0.042 m ahead of origin, 0.05 m high) ---
CAM_W, CAM_H, CAM_FOV = 100, 100, 1.047
CAM_X = 0.027           # m ahead of the wheel axle
CAM_HEIGHT = 0.05       # m above the floor
