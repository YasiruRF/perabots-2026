"""Constants shared by all controller modules. Tune values here."""

TIME_STEP = 64          # ms per control step
# Wheel acceleration limit: the wheels sit 1.5 cm ahead of the body centre, so stopping too hard pitches the
# car onto its nose and lifts the rear off the caster. 125 rad/s^2 = 2.5 m/s^2 at the 0.02 m wheel radius.
WHEEL_ACCEL = 125.0     # rad/s^2, lower it if the rear still lifts
MAX_SPEED = 10.0        # rad/s, motor maxVelocity (Webots default; the drivetrain is locked by the rulebook)

# Robot geometry (from TwoWheelRobot.proto - locked by the rulebook)
WHEEL_RADIUS = 0.02     # m
AXLE_LENGTH = 0.064     # m, distance between the two wheels
AXLE_X = 0.015          # m, wheel axle ahead of the body centre (team wheel shift in TwoWheelRobot.proto)

# Sensor ranges (see lookupTable values in TwoWheelRobot.proto)
DS_MAX = 500            # all ds_* sensors read 0-500 mm, 500 = nothing in range

# --- SLAM / navigation ---
GRID_RES = 0.025        # m, occupancy-grid cell size
ROBOT_RADIUS = 0.065    # m, swept radius around the wheel axle (used to inflate obstacles)
NEAR_RADIUS = 0.10      # m, soft keep-away band around obstacles (path cost only)
V_MAX = 0.20            # m/s, Section 1 cruise speed (wheel limit is MAX_SPEED*WHEEL_RADIUS = 0.20)
V_TARGET = 0.20         # m/s, Section 1 speed once red floor (the transition) is in sight
V_MAZE = 0.18           # m/s, Section 2 cruise speed (narrow 23.8 cm corridors)

# Distance-sensor poses relative to the wheel axle (axle is 0.015 m ahead of the robot origin):
# (Readings field, x forward, y left, mounting angle), from TwoWheelRobot.proto
SENSOR_POSES = (
    ('front',       0.026,  0.0,    0.0),
    ('left',        0.015,  0.026,  1.5708),
    ('right',       0.015, -0.026, -1.5708),
    ('front_left',  0.026,  0.02,   0.7854),
    ('front_right', 0.026, -0.02,  -0.7854),
    ('front_l15',   0.026,  0.008,  0.2618),
    ('front_r15',   0.026, -0.008, -0.2618),
    ('front_l30',   0.026,  0.014,  0.5236),
    ('front_r30',   0.026, -0.014, -0.5236),
)
COLOR_SENSOR_X = 0.02   # m, colour sensor sample point ahead of the wheel axle

START_ZONE_CLEAR = 0.40  # m from the start pose before a red tile counts as the transition zone
TILE_SIZE = 0.25         # m, a coloured tile fills a whole maze cell (rulebook cell pitch)
TILE_MERGE_DIST = 0.18   # m, a point this close to a registered tile centre is on that tile (half the cell diagonal)
TILE_MIN_COLUMNS = 3     # image columns that must agree before the camera counts a tile

# --- Forward camera (TwoWheelRobot.proto: 100x100, fov 1.047, 0.042 m ahead of origin, 0.05 m high) ---
CAM_W, CAM_H, CAM_FOV = 100, 100, 1.047
CAM_X = 0.027           # m ahead of the wheel axle
CAM_HEIGHT = 0.05       # m above the floor

# --- Section 2 tile handling ---
V_CENTRE = 0.06          # m/s, creep speed while centring on a tile
V_END = 0.10             # m/s, creep speed while centring on the red end cell

# --- Run telemetry (telemetry.py) ---
PRINT_PERIOD = 1.0       # s of simulation time between status lines in the Webots console
GUI_ENABLED = True       # open the live status window (gui.py, display only); False = console only
