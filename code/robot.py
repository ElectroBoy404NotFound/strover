from machine import Pin, UART, WDT, I2C, PWM
import time

wdt = WDT(timeout=250)
uart = UART(0, baudrate=9600, tx=Pin(0), rx=Pin(1))

# ---------------------------------------------------------------- settings
PWM_FREQ    = 2000   # Hz, motor PWM frequency
BASE_SPEED  = 0.80   # 0..1, straight-line speed (leave headroom to correct!)
TURN_SPEED  = 1.00   # 0..1, speed while spinning with a / d

# Heading-hold PID (error in degrees, output is a speed fraction 0..1)
KP = 0.03            # proportional: how hard to push back per degree of error
KI = 0.01            # integral: removes the constant bias from mismatched motors
KD = 0.003           # derivative: uses gyro rate directly, damps wobble
MAX_CORR  = 0.40     # max speed difference applied by the correction
INTEG_MAX = 20.0     # anti-windup clamp (deg*s)

LOOP_US  = 5000      # gyro/PID update period (5 ms = 200 Hz)
GZ_SIGN  = 1         # set to -1 if the board is mounted so +Z points down

# ---------------------------------------------------------------- motors
class Motor:
    """H-bridge motor with PWM on both inputs. speed: -1.0 .. +1.0"""
    def __init__(self, pin1, pin2):
        self.pwm1 = PWM(Pin(pin1))
        self.pwm2 = PWM(Pin(pin2))
        self.pwm1.freq(PWM_FREQ)
        self.pwm2.freq(PWM_FREQ)
        self.halt()

    def drive(self, speed):
        speed = max(-1.0, min(1.0, speed))
        duty = int(abs(speed) * 65535)
        if speed > 0:
            self.pwm1.duty_u16(duty)
            self.pwm2.duty_u16(0)
        elif speed < 0:
            self.pwm1.duty_u16(0)
            self.pwm2.duty_u16(duty)
        else:
            self.pwm1.duty_u16(0)
            self.pwm2.duty_u16(0)

    def halt(self):
        self.drive(0)

motor_right = Motor(16, 17)
motor_left = Motor(18, 19)

# ---------------------------------------------------------------- MPU6050
class MPU6050:
    ADDR = 0x68
    GYRO_LSB_PER_DPS = 65.5   # +/-500 dps range

    def __init__(self, i2c):
        self.i2c = i2c
        self.bias = 0.0
        i2c.writeto_mem(self.ADDR, 0x6B, b'\x01')   # wake, gyro-X PLL clock
        time.sleep_ms(100)
        wdt.feed()
        i2c.writeto_mem(self.ADDR, 0x1A, b'\x03')   # DLPF ~44 Hz
        i2c.writeto_mem(self.ADDR, 0x1B, b'\x08')   # gyro range +/-500 dps

    def raw_gz(self):
        d = self.i2c.readfrom_mem(self.ADDR, 0x47, 2)
        v = (d[0] << 8) | d[1]
        if v & 0x8000:
            v -= 65536
        return v * GZ_SIGN

    def calibrate(self, n=200):
        """Average the gyro while stationary to find its zero offset."""
        total = 0
        for _ in range(n):
            total += self.raw_gz()
            time.sleep_ms(2)
            wdt.feed()
        self.bias = total / n

    def yaw_rate(self):
        """Degrees/second, positive = counter-clockwise (turning left)."""
        return (self.raw_gz() - self.bias) / self.GYRO_LSB_PER_DPS

imu = None
try:
    i2c = I2C(1, sda=Pin(2), scl=Pin(3), freq=400000)
    imu = MPU6050(i2c)
    imu.calibrate()
    uart.write(b"MPU6050 OK\r\n")
except Exception as e:
    imu = None
    uart.write(b"MPU6050 NOT FOUND - running open loop\r\n")

# ---------------------------------------------------------------- state
IDLE, STRAIGHT, TURN = 0, 1, 2
mode = IDLE
direction = 1          # +1 forward, -1 backward (STRAIGHT mode)
gyro_assist = True
heading = 0.0          # deg, relative to heading when the move started
integ = 0.0
last_us = time.ticks_us()

def start_straight(d):
    global mode, direction, heading, integ, last_us
    mode = STRAIGHT
    direction = d
    heading = 0.0
    integ = 0.0
    last_us = time.ticks_us()
    motor_left.drive(d * BASE_SPEED)
    motor_right.drive(d * BASE_SPEED)

def forward():
    start_straight(1)

def backward():
    start_straight(-1)

def left():
    global mode
    mode = TURN
    motor_right.drive(TURN_SPEED)
    motor_left.drive(-TURN_SPEED)

def right():
    global mode
    mode = TURN
    motor_right.drive(-TURN_SPEED)
    motor_left.drive(TURN_SPEED)

def halt():
    global mode
    mode = IDLE
    motor_right.halt()
    motor_left.halt()

def toggle_assist():
    global gyro_assist
    gyro_assist = not gyro_assist
    uart.write(b"GYRO ASSIST ON\r\n" if gyro_assist else b"GYRO ASSIST OFF\r\n")
    if mode == STRAIGHT:        # re-apply plain speeds / restart the hold
        start_straight(direction)

def recalibrate():
    halt()
    if imu:
        uart.write(b"CALIBRATING - KEEP STILL\r\n")
        imu.calibrate()
        uart.write(b"CALIBRATION DONE\r\n")
    else:
        uart.write(b"NO IMU\r\n")

def update_heading_hold():
    """Run the PID while driving straight. Call as often as possible."""
    global heading, integ, last_us, imu
    now = time.ticks_us()
    dt_us = time.ticks_diff(now, last_us)
    if dt_us < LOOP_US:
        return
    last_us = now
    dt = dt_us / 1e6

    try:
        rate = imu.yaw_rate()
    except OSError:
        # IMU dropped out: fall back to plain open-loop driving
        imu = None
        motor_left.drive(direction * BASE_SPEED)
        motor_right.drive(direction * BASE_SPEED)
        uart.write(b"IMU ERROR - OPEN LOOP\r\n")
        return

    heading += rate * dt                     # +ve = drifted left (CCW)
    integ += heading * dt
    integ = max(-INTEG_MAX, min(INTEG_MAX, integ))

    corr = KP * heading + KI * integ + KD * rate
    corr = max(-MAX_CORR, min(MAX_CORR, corr))

    # Drifted left -> speed up the left wheel / slow the right (forward).
    # The wheel effect on yaw is mirrored when reversing, hence "direction".
    left_mag = BASE_SPEED + direction * corr
    right_mag = BASE_SPEED - direction * corr
    left_mag = max(0.0, min(1.0, left_mag))
    right_mag = max(0.0, min(1.0, right_mag))

    motor_left.drive(direction * left_mag)
    motor_right.drive(direction * right_mag)

# ---------------------------------------------------------------- commands
commands = {
    "w": forward,
    "a": left,
    "d": right,
    "s": backward,
    "h": halt,
    "g": toggle_assist,
    "c": recalibrate,
}

uart.write(b"HELLO WORLD\r\n")
while True:
    try:
        if uart.any():
            data = uart.read()
            print(data)
            if data:
                try:
                    c = data.decode().strip().lower()
                except UnicodeError:
                    c = ""
                uart.write(c)

                for cmd in c:
                    if cmd in commands:
                        commands[cmd]()
                        uart.write((cmd.upper() + "\r\n").encode())
                    else:
                        uart.write(b"UNKNOWN COMMAND\r\n")

        if mode == STRAIGHT and imu and gyro_assist:
            update_heading_hold()

        wdt.feed()
    except KeyboardInterrupt:
        machine.mem32[0x40058000] &= ~(1 << 30) # Clear WDT

