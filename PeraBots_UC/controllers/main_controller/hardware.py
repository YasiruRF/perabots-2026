"""All Webots device access lives here: one read() for sensors, setters for outputs.

Device names must match TwoWheelRobot.proto.
"""

from dataclasses import dataclass

from controller import Robot

from config import TIME_STEP, MAX_SPEED, WHEEL_ACCEL


@dataclass
class Readings:
    front: float            # mm, 0-500 (500 = nothing within 0.5 m)
    left: float             # mm
    right: float            # mm
    front_left: float       # mm, 45 deg diagonal
    front_right: float      # mm, 45 deg diagonal
    front_l15: float        # mm, forward fan: 15 and 30 degree beams
    front_r15: float
    front_l30: float
    front_r30: float
    floor_rgb: tuple        # (r, g, b) 0-255, average of the downward colour sensor
    roll: float             # rad, from the InertialUnit
    pitch: float            # rad
    yaw: float              # rad, heading (-pi..pi, 0 = facing +X at start of world)
    gyro: tuple             # (wx, wy, wz) rad/s, wz = turning rate
    left_wheel: float       # rad, wheel encoder (PositionSensor)
    right_wheel: float      # rad
    camera_image: bytes     # forward camera raw BGRA image (use Camera.imageGet* helpers)


class Hardware:
    def __init__(self):
        self.robot = Robot()
        get = self.robot.getDevice

        self.left_motor = get('left_wheel_motor')
        self.right_motor = get('right_wheel_motor')
        for m in (self.left_motor, self.right_motor):
            m.setPosition(float('inf'))
            m.setAcceleration(WHEEL_ACCEL)     # ramp speed changes instead of jumping (keeps the rear on the caster)
            m.setVelocity(0.0)
        # never command more than the motors allow (Webots errors above maxVelocity)
        self.max_speed = min(MAX_SPEED, self.left_motor.getMaxVelocity(), self.right_motor.getMaxVelocity())

        self.led_blue = get('led_blue')
        self.led_green = get('led_green')

        self.ds_front = get('ds_front')
        self.ds_left = get('ds_left')
        self.ds_right = get('ds_right')
        self.ds_front_left = get('ds_front_left')
        self.ds_front_right = get('ds_front_right')
        self.ds_front_l15 = get('ds_front_l15')
        self.ds_front_r15 = get('ds_front_r15')
        self.ds_front_l30 = get('ds_front_l30')
        self.ds_front_r30 = get('ds_front_r30')
        self.imu = get('imu')
        self.gyro = get('gyro')
        self.left_enc = get('left_wheel_sensor')
        self.right_enc = get('right_wheel_sensor')
        self.camera = get('camera')
        self.color_sensor = get('color_sensor')
        for d in (self.ds_front, self.ds_left, self.ds_right,
                  self.ds_front_left, self.ds_front_right,
                  self.ds_front_l15, self.ds_front_r15, self.ds_front_l30, self.ds_front_r30,
                  self.imu, self.gyro, self.left_enc, self.right_enc,
                  self.camera, self.color_sensor):
            d.enable(TIME_STEP)

    def step(self):
        """Advance the simulation one control step. Returns False when Webots quits."""
        return self.robot.step(TIME_STEP) != -1

    def read(self):
        cs = self.color_sensor
        img = cs.getImage()
        w, h = cs.getWidth(), cs.getHeight()
        n = w * h
        rgb = tuple(sum(f(img, w, x, y) for x in range(w) for y in range(h)) // n
                    for f in (cs.imageGetRed, cs.imageGetGreen, cs.imageGetBlue)) if img else (0, 0, 0)
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        return Readings(
            front=self.ds_front.getValue(),
            left=self.ds_left.getValue(),
            right=self.ds_right.getValue(),
            front_left=self.ds_front_left.getValue(),
            front_right=self.ds_front_right.getValue(),
            front_l15=self.ds_front_l15.getValue(),
            front_r15=self.ds_front_r15.getValue(),
            front_l30=self.ds_front_l30.getValue(),
            front_r30=self.ds_front_r30.getValue(),
            floor_rgb=rgb,
            roll=roll, pitch=pitch, yaw=yaw,
            gyro=tuple(self.gyro.getValues()),
            left_wheel=self.left_enc.getValue(),
            right_wheel=self.right_enc.getValue(),
            camera_image=self.camera.getImage(),
        )

    def drive(self, left, right):
        """Wheel speeds in rad/s, clamped to +-max_speed (the motors' limit)."""
        clamp = lambda v: max(-self.max_speed, min(self.max_speed, v))
        self.left_motor.setVelocity(clamp(left))
        self.right_motor.setVelocity(clamp(right))

    def stop(self):
        self.drive(0, 0)

    def show_majority(self, color):
        """Light the required LED: 'blue' or 'green' (rulebook 4.4 - only use for this)."""
        self.led_blue.set(1 if color == 'blue' else 0)
        self.led_green.set(1 if color == 'green' else 0)
