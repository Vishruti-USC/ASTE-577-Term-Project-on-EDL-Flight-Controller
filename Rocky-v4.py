#!/usr/bin/env python3
"""
EDL flight computer for a Raspberry Pi 3B+ drop test.

The package is released from 0.4 m and is in free fall under Earth
gravity for about 0.29 seconds. A
MPU-6050 and a BMP280 ride with three LEDs. The flight computer treats
that short fall as a lifting-body entry: measured fall distance advances
an equilibrium-glide trajectory, and the course heating and load-factor
equations decide when peak heat flux and peak deceleration occur.

Wiring (BCM), matching the attached diagram:
  MPU-6050 and BMP280 share I2C bus 1
    3V3 -> Pin 1, GND -> Pin 6, SDA -> Pin 3 (GPIO2), SCL -> Pin 5 (GPIO3)
    MPU-6050 address 0x68, BMP280 address 0x76
  LED 1 event (red)      GPIO 4  (Pin 7)  -> 330 ohm -> LED -> GND Pin 9
  LED 2 countdown (green) GPIO 17 (Pin 11) -> 330 ohm -> LED -> GND Pin 9
  LED 3 fault (red)      GPIO 24 (Pin 18) -> 330 ohm -> LED -> GND Pin 9

LED 1 is off except for a 200 ms solid pulse at each critical event.
LED 2 stays off until Touchdown Confirmed. It then blinks 10 times
during the 10 s landing counter and stays on after that counter.
LED 3 is off, and stays on only while a pressure or temperature fault
is present.

Critical events, in order:
  Atmospheric Entry Initiated
  Peak Heat Flux (max. Q)
  Peak deceleration
  Heatshield Jettisoned
  Aerodynamic Decelerator (IAD) Inflated
  Back Shell Separated
  Retro Engines Ignited
  Terminal Velocity Attained
  Landing Legs for Attenuation Deployed
  Touchdown Confirmed
  Retro Engines Shut Down

Touchdown Confirmed fires on the first sample whose Z acceleration,
gravity removed, is below -10 m/s^2. The console word IMPACT uses that
same test. The landing counter then runs for 10 s and stays on screen.
Retro Engines Shut Down follows 10 ms after Touchdown Confirmed.

The workbook "EDL Flight Computer data.xlsx" has two worksheets because a
CSV file cannot hold named tabs:
  Main Console
  Critical Events & Fault Cond.
Excel limits a sheet name to 31 characters, so the second tab is that
shortening of "Critical Events & Fault Conditions". The on-screen window
uses the full title. Atmospheric Entry Initiated is emailed, with no
attachment, at the moment that line is printed. Touchdown Confirmed
is emailed at the moment that line is printed, with the Excel workbook
attached. That attachment keeps Main Console columns A through Q.
Both messages include the live console telemetry from that instant,
without Delta_t_ms. The other critical events are shown and logged
only. Ctrl+C or Ctrl+Z
stops logging and leaves the console and that window open.
Set that account's
Gmail app password before starting:

  EDL_SMTP_PASS   a Gmail app password for vishrutigaems@gmail.com

Run on the Pi after calibration, then release the package:
  python3 sensorx2xLEDx10accelxlandingxtimer.py
Offline check, no hardware:
  python3 sensorx2xLEDx10accelxlandingxtimer.py --self-test
"""

import argparse
import math
import os
import queue
import signal
import smtplib
import ssl
import tempfile
import threading
import time
import zipfile
from email.message import EmailMessage
from xml.sax.saxutils import escape as xml_escape

# ---------------------------------------------------------------------------
# Sensor and drop configuration
# ---------------------------------------------------------------------------
MPU_DEFAULT_ADDRESS = 0x68
BMP_DEFAULT_ADDRESS = 0x76
I2C_BUS_NUMBER = 1

LOCAL_SEA_LEVEL_HPA = 1013.25
BMP_SAMPLE_INTERVAL_SEC = 0.10
PRINT_INTERVAL_SEC = 0.25

LED_EVENT_PIN = 4
LED_COUNTDOWN_PIN = 17
LED_FAULT_PIN = 24
EVENT_PULSE_S = 0.200

ACCEL_RANGE_G = 8
GYRO_RANGE_DPS = 2000
DLPF_CODE_98HZ = 0x02

GRAVITY = 9.80665
KP_TILT = 2.0
STATIONARY_ACCEL_TOL = 0.12 * GRAVITY
STATIONARY_GYRO_TOL = math.radians(4.0)
TILT_ACCEL_TOL = 0.25 * GRAVITY
TILT_GYRO_TOL = math.radians(30.0)
# 0.5 g is still far below a hand-held reading and tolerates the offset a
# cheap MPU-6050 leaves during a real drop.
FREEFALL_SPECIFIC_FORCE = 0.50 * GRAVITY
ANG_ACC_WINDOW = 5
MAX_DT = 0.20

# Hand release onto a pillow. 0.4 m of free fall from rest is about 0.29 s.
DROP_HEIGHT_M = 0.4
COUNTDOWN_LEAD_S = 10.0
COUNTDOWN_TOTAL_MS = 10000
COUNTDOWN_STEP_MS = 100
# Ten on/off blinks across the landing counter, then solid when it ends.
COUNTDOWN_BLINKS = 10
COUNTDOWN_BLINK_S = COUNTDOWN_LEAD_S / (2.0 * COUNTDOWN_BLINKS)

# Touchdown and console IMPACT when Z acceleration, gravity removed,
# is below this value. Free fall sits just above it, near -9.81.
TOUCHDOWN_AZ = -10.0
# Console "STILL" is world +Z acceleration, gravity removed, near zero.
# Rotation does not change this word.
STILL_AZ_MPS2 = 1.0
RETRO_SHUTDOWN_DELAY_S = 0.010
FREEFALL_ARM_SAMPLES = 3

# Earth lifting-body entry. Ve and gamma are a shallow hypersonic entry
# (orbital speed, flight-path angle steep enough to enter and shallow
# enough that equilibrium glide is the right model).
VE_MPS = 7800.0
GAMMA_DEG = -1.5
LIFT_DRAG = 1.0
BETA_KG_M2 = 350.0
NOSE_RADIUS_M = 0.5
EARTH_RADIUS_M = 6371.0e3
RHO0_KG_M3 = 1.225
DENSITY_SCALE_1PM = 1.38e-4
CSG_EARTH = 1.7415e-4
# Peak deceleration is declared at 95% of the equilibrium-glide n_max,
# which the lifting-entry relation only reaches as speed falls.
PEAK_DECEL_FRACTION = 0.95
# Real glide from Ve down to that load factor is compressed so the peak
# lands 0.32 s after release. A 0.4 m drop ends sooner, and any callouts
# still waiting are printed before Touchdown Confirmed.
T_PEAK_DECEL_DROP_S = 0.32

# Timed callouts after peak deceleration. These demonstration intervals
# keep EDL order. Touchdown Confirmed is held until the last of them.
HEATSHIELD_DELAY_S = 0.050
IAD_DELAY_S = 0.050
BACKSHELL_DELAY_S = 0.050
RETRO_IGNITE_DELAY_S = 0.040
TERMINAL_DELAY_S = 0.050
LEGS_DELAY_S = 0.040

# Faults are absolute thresholds on the BMP280, not a shift from the
# calibration reading. Squeezing the sensor raises pressure. Hot air
# raises temperature. The red LED follows the live measurement.
P_NOMINAL_HPA = 959.77
P_FAULT_DELTA_HPA = 2.0
T_NOMINAL_C = 22.0
T_FAULT_C = 55.0
FAULT_CONFIRM_SAMPLES = 2
FAULT_RESPONSE_DELAY_S = 1.0

MAIL_TO = "vishrutigaems@gmail.com"
SMTP_HOST = "smtp.gmail.com"
SMTP_PORT = 587
WORKBOOK_NAME = "EDL Flight Computer data.xlsx"
# Excel refuses a worksheet name longer than 31 characters.
SHEET_MAIN = "Main Console"
SHEET_EVENTS = "Critical Events & Fault Cond."
WINDOW_TITLE = "Critical Events & Fault Conditions"

EVENT_ENTRY = "Atmospheric Entry Initiated"
EVENT_HEAT = "Peak Heat Flux (max. Q)"
EVENT_DECEL = "Peak deceleration"
EVENT_HEATSHIELD = "Heatshield Jettisoned"
EVENT_IAD = "Aerodynamic Decelerator (IAD) Inflated"
EVENT_BACKSHELL = "Back Shell Separated"
EVENT_RETRO_ON = "Retro Engines Ignited"
EVENT_TERMINAL = "Terminal Velocity Attained"
EVENT_LEGS = "Landing Legs for Attenuation Deployed"
EVENT_TOUCHDOWN = "Touchdown Confirmed"
EVENT_RETRO_OFF = "Retro Engines Shut Down"
EVENT_POST_LANDING = "10 seconds Countdown timer completed"
POST_LANDING_SUBJECT = "Post Landing Confirmation: 10 Seconds Time Counter Completed"

FAULT_PRESSURE = "Fault detected! Pressure Overshoot"
FAULT_TEMP = "Fault detected! Temperature Overshoot"
FAULT_RESPONSE = "Initiate Fault Response"
FAULT_PRESSURE_ACTION = (
    "Reducing propellant mass flow rates to reduce the Engine Chamber Pressure"
)
FAULT_TEMP_ACTION_1 = "Power down non-critical electronics completed"
FAULT_TEMP_ACTION_2 = "Mass flow rate of coolant in Heat Exchanger Tubes increased."

MAIN_HEADER = [
    "t_s", "phase",
    "ax_mps2", "ay_mps2", "az_mps2",
    "vx_mps", "vy_mps", "vz_mps",
    "px_m", "py_m", "pz_m",
    "roll_deg", "pitch_deg", "yaw_deg",
    "pressure_hpa", "temp_c", "rel_alt_m",
    "freefall", "entry_speed_mps", "q_w_m2", "load_factor_n",
    "tgo_s", "shown_on_console",
]
# Touchdown Confirmed mail keeps Main Console columns A-Q.
# Column R is freefall; everything from there is left out of that attachment.
TOUCHDOWN_MAIL_COLUMNS = 17


# ---------------------------------------------------------------------------
# Lifting-entry relations (ASTE 577 formula sheet)
# ---------------------------------------------------------------------------
def n_max_lifting():
    """Peak load factor of equilibrium glide: n_max = (g/g_e) / (L/D)."""
    return 1.0 / LIFT_DRAG


def glide_tau(speed):
    """Equilibrium-glide time function.

    dt = 0.5 * sqrt(r/g) * (L/D) * ln[(1 + V^2/rg) / (1 - V^2/rg)]
    The time to slow from V1 to V2 is tau(V1) - tau(V2).
    """
    x = (speed * speed) / (EARTH_RADIUS_M * GRAVITY)
    x = min(0.999999, max(1e-12, x))
    return (
        0.5
        * math.sqrt(EARTH_RADIUS_M / GRAVITY)
        * LIFT_DRAG
        * math.log((1.0 + x) / (1.0 - x))
    )


def density_from_speed(speed):
    """Invert V(h) for density along the equilibrium glide.

    V = sqrt( g r / (1 + rho (L/D) r / (2 beta)) )
    """
    if speed < 1.0:
        return RHO0_KG_M3
    ratio = (GRAVITY * EARTH_RADIUS_M) / (speed * speed)
    if ratio <= 1.0:
        return 0.0
    return (ratio - 1.0) * 2.0 * BETA_KG_M2 / (LIFT_DRAG * EARTH_RADIUS_M)


def heat_flux(speed):
    """Sutton-Graves convective heat rate, q = Csg * sqrt(rho/Rn) * V^3."""
    rho = density_from_speed(speed)
    return CSG_EARTH * math.sqrt(max(rho, 0.0) / NOSE_RADIUS_M) * speed ** 3


def load_factor(speed):
    """Lifting-entry load factor n = |1 - V^2/(r g)| / (L/D)."""
    return abs(1.0 - (speed * speed) / (EARTH_RADIUS_M * GRAVITY)) / LIFT_DRAG


TAU_ENTRY = glide_tau(VE_MPS)
V_PEAK_HEAT = 0.816 * VE_MPS
V_PEAK_DECEL = math.sqrt((1.0 - PEAK_DECEL_FRACTION) * EARTH_RADIUS_M * GRAVITY)
GLIDE_TIME_SCALE = (TAU_ENTRY - glide_tau(V_PEAK_DECEL)) / T_PEAK_DECEL_DROP_S


def entry_speed(t_fall):
    """Hypersonic speed after t_fall seconds of the drop.

    Measured fall time is scaled onto the equilibrium-glide clock, so
    V drops from Ve through 0.816 Ve (peak heating) and on to the
    peak-deceleration speed inside the free-fall window.
    """
    if t_fall <= 0.0:
        return VE_MPS
    target = TAU_ENTRY - t_fall * GLIDE_TIME_SCALE
    floor = glide_tau(80.0)
    if target <= floor:
        return 80.0
    lo, hi = 80.0, VE_MPS
    for _ in range(48):
        mid = 0.5 * (lo + hi)
        if glide_tau(mid) > target:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def time_to_touchdown(z, vz, az, ground_z):
    """Seconds until world-frame Z reaches the ground. None if it will not."""
    # z + vz t + 0.5 az t^2 = ground_z
    c = z - ground_z
    if c <= 0.0:
        return 0.0
    if abs(az) < 0.05:
        if vz < -0.2:
            return -c / vz
        return None
    a = 0.5 * az
    disc = vz * vz - 4.0 * a * c
    if disc < 0.0:
        return None
    root = math.sqrt(disc)
    times = []
    for sign in (-1.0, 1.0):
        t = (-vz + sign * root) / (2.0 * a)
        if t > 0.0:
            times.append(t)
    if not times:
        return None
    return min(times)


def format_stamp(dt_s):
    """T0 at the opening row, otherwise T0 + delta_t in seconds."""
    if dt_s < 5e-4:
        return "T0"
    return "T0 + {:.3f} s".format(dt_s)


def format_countdown(remaining_ms):
    """Landing-counter readout in seconds, to the 0.1 s step."""
    return "{:.1f} s".format(remaining_ms / 1000.0)


def countdown_remaining_ms(elapsed_s, total_ms=COUNTDOWN_TOTAL_MS, step_ms=COUNTDOWN_STEP_MS):
    steps = int(elapsed_s * 1000.0 // step_ms)
    return max(0, total_ms - steps * step_ms)


def ballistic_peak_decel_g():
    """Allen-Eggers peak deceleration, for the banner. Not the live trigger.

    n_max = Ve^2 * A * sin|gamma| / (2 g exp(1))
    """
    return (
        VE_MPS * VE_MPS
        * DENSITY_SCALE_1PM
        * math.sin(math.radians(abs(GAMMA_DEG)))
        / (2.0 * GRAVITY * math.e)
    )


# ---------------------------------------------------------------------------
# Vector and quaternion utilities
# ---------------------------------------------------------------------------
def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vscale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vcross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def vnorm(a):
    return math.sqrt(vdot(a, a))


def vnormalize(a):
    n = vnorm(a)
    if n < 1e-12:
        return (0.0, 0.0, 0.0)
    return vscale(a, 1.0 / n)


def vmean(samples):
    n = float(len(samples))
    return (
        sum(s[0] for s in samples) / n,
        sum(s[1] for s in samples) / n,
        sum(s[2] for s in samples) / n,
    )


def quat_normalize(q):
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def quat_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_rotate(q, v):
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def euler_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return quat_normalize((
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ))


def quat_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (roll, pitch, yaw)


def quat_from_accel(specific_force):
    ax, ay, az = specific_force
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
    return euler_to_quat(roll, pitch, 0.0)


def quat_integrate(q, omega, dt):
    ox, oy, oz = omega
    mag = math.sqrt(ox * ox + oy * oy + oz * oz)
    half = 0.5 * mag * dt
    if mag < 1e-12:
        return quat_normalize(q)
    s = math.sin(half) / mag
    dq = (math.cos(half), ox * s, oy * s, oz * s)
    return quat_normalize(quat_mul(q, dq))


def _lin_acc(q, specific_force, gravity):
    f_world = quat_rotate(q, specific_force)
    return (f_world[0], f_world[1], f_world[2] - gravity)


# ---------------------------------------------------------------------------
# Strapdown estimator
# ---------------------------------------------------------------------------
class InertialEstimator:
    """Integrate bias-corrected specific force and angular rate. Z is up."""

    def __init__(self, gravity=GRAVITY):
        self.gravity = gravity
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.lin_vel = (0.0, 0.0, 0.0)
        self.lin_pos = (0.0, 0.0, 0.0)
        self.t_prev = None
        self.omega_prev = (0.0, 0.0, 0.0)
        self._alpha_hist = []

    def align(self, specific_force):
        self.q = quat_from_accel(specific_force)
        self.lin_vel = (0.0, 0.0, 0.0)
        self.lin_pos = (0.0, 0.0, 0.0)
        self.t_prev = None
        self._alpha_hist = []

    def update(self, specific_force, omega, timestamp):
        f_mag = vnorm(specific_force)
        w_mag = vnorm(omega)
        freefall = f_mag < FREEFALL_SPECIFIC_FORCE
        stationary = (
            abs(f_mag - self.gravity) < STATIONARY_ACCEL_TOL
            and w_mag < STATIONARY_GYRO_TOL
        )
        if self.t_prev is None:
            self.t_prev = timestamp
            self.omega_prev = omega
            return self._state(specific_force, omega, (0.0, 0.0, 0.0), freefall, True)

        dt = timestamp - self.t_prev
        # A late sample must not be called "not falling". The events window
        # often makes the loop slower than 50 ms, and that was keeping the
        # phase at HOLD after release. Skip only the integration.
        if dt <= 0.0 or dt > MAX_DT:
            self.t_prev = timestamp
            self.omega_prev = omega
            return self._state(specific_force, omega, (0.0, 0.0, 0.0), freefall, stationary)
        tilt_ok = (
            abs(f_mag - self.gravity) < TILT_ACCEL_TOL
            and w_mag < TILT_GYRO_TOL
        )

        omega_used = omega
        if tilt_ok:
            up_body = quat_rotate(quat_conj(self.q), (0.0, 0.0, 1.0))
            error = vcross(vnormalize(specific_force), up_body)
            omega_used = vadd(omega, vscale(error, KP_TILT))

        self.q = quat_integrate(self.q, omega_used, dt)
        lin_acc = _lin_acc(self.q, specific_force, self.gravity)

        if stationary:
            self.lin_vel = (0.0, 0.0, 0.0)
        else:
            v_new = vadd(self.lin_vel, vscale(lin_acc, dt))
            self.lin_pos = vadd(
                self.lin_pos,
                vscale(vadd(self.lin_vel, v_new), 0.5 * dt),
            )
            self.lin_vel = v_new

        ang_acc = vscale(vsub(omega, self.omega_prev), 1.0 / dt)
        self._alpha_hist.append(ang_acc)
        if len(self._alpha_hist) > ANG_ACC_WINDOW:
            self._alpha_hist.pop(0)
        ang_acc_avg = vmean(self._alpha_hist)

        self.t_prev = timestamp
        self.omega_prev = omega
        return self._state(specific_force, omega, ang_acc_avg, freefall, stationary)

    def _state(self, specific_force, omega, ang_acc, freefall, stationary):
        return {
            "lin_acc": _lin_acc(self.q, specific_force, self.gravity),
            "lin_vel": self.lin_vel,
            "lin_pos": self.lin_pos,
            "ang_acc": ang_acc,
            "ang_vel": omega,
            "ang_disp": quat_to_euler(self.q),
            "specific_force": specific_force,
            "freefall": freefall,
            "stationary": stationary,
        }


# ---------------------------------------------------------------------------
# Event director
# ---------------------------------------------------------------------------
class Record:
    def __init__(self, when, name, critical, t0):
        self.when = when
        self.name = name
        self.critical = critical
        self.dt = when - t0
        self.detail = None
        self.subject = None

    @property
    def stamp(self):
        return format_stamp(self.dt)

    @property
    def dt_ms(self):
        return int(round(self.dt * 1000.0))


class Tick:
    def __init__(self):
        self.new_rows = []
        self.start_countdown = False
        self.touchdown_edge = False
        self.countdown_done = False
        self.fault_on = False
        self.entry_speed = VE_MPS
        self.heat_flux = 0.0
        self.load_factor = 0.0
        self.tgo = None
        self.phase = "HOLD"


class EventDirector:
    """Turn IMU and BMP280 samples into the EDL callouts and the faults."""

    def __init__(self, drop_height_m=DROP_HEIGHT_M):
        self.drop_height_m = drop_height_m
        self.ground_z = -drop_height_m
        self.t0 = None
        self.records = []
        self._due = []
        self._ff_count = 0
        self.fall_latched = False
        self.t_fall = 0.0
        self.distance_m = 0.0
        self._prev_speed = VE_MPS
        self.speed = VE_MPS
        self.heat = 0.0
        self.n_load = 0.0
        self.heat_done = False
        self.decel_done = False
        self.sequence_done = False
        self.touchdown_pending = False
        self.landing_t0 = None
        self.post_landing_sent = False
        self.touchdown = False
        self.countdown_started = False
        self._tgo_hits = 0
        self.phase = "HOLD"
        self.pressure_fault = False
        self.temp_fault = False
        self._p_hi = 0
        self._p_lo = 0
        self._t_hi = 0
        self._t_lo = 0

    def start(self, now):
        self.t0 = now
        return self._emit(now, EVENT_ENTRY, True)

    def update(self, now, state, pressure_hpa, temp_c, rel_alt_m, bmp_fresh):
        tick = Tick()
        if self.t0 is None:
            return tick

        self._advance_entry(state, rel_alt_m)
        tick.entry_speed = self.speed
        tick.heat_flux = self.heat
        tick.load_factor = self.n_load
        tick.phase = self.phase

        self._peaks(now, tick)
        self._mark_impact(now, state, tick)
        self._finish_sequence_for_impact(now, tick)
        self._fire_due(now, tick)
        self._emit_touchdown(now, tick)
        self._finish_countdown(now, tick)
        if bmp_fresh:
            self._faults(now, pressure_hpa, temp_c, tick)
        tick.fault_on = self.pressure_fault or self.temp_fault
        tick.tgo = self._tgo(state)
        return tick

    def _advance_entry(self, state, rel_alt_m):
        if state["freefall"]:
            self._ff_count += 1
        else:
            self._ff_count = max(0, self._ff_count - 1)
        if self._ff_count >= FREEFALL_ARM_SAMPLES:
            self.fall_latched = True
            if self.phase == "HOLD":
                self.phase = "ENTRY"

        z = state["lin_pos"][2]
        d_imu = max(0.0, -z)
        d_baro = max(0.0, -rel_alt_m) if rel_alt_m is not None else d_imu
        # BMP280 altitude noise is about a metre, and a squeeze looks like
        # hundreds of metres. Use it only after the IMU has already fallen
        # a metre and the two heights still agree, so it cannot skip a peak.
        if d_imu >= 1.0 and abs(d_baro - d_imu) <= 0.75:
            distance = 0.85 * d_imu + 0.15 * d_baro
        else:
            distance = d_imu
        self.distance_m = distance

        if self.fall_latched and not self.touchdown:
            t_new = math.sqrt(max(0.0, 2.0 * distance / GRAVITY))
            if t_new > self.t_fall:
                self.t_fall = t_new
            self.speed = entry_speed(self.t_fall)
            self.heat = heat_flux(self.speed)
            self.n_load = load_factor(self.speed)

    def _peaks(self, now, tick):
        if self.fall_latched and not self.heat_done:
            if self._prev_speed > V_PEAK_HEAT >= self.speed:
                self.heat_done = True
                self.phase = "PEAK HEAT"
                tick.new_rows.append(self._emit(now, EVENT_HEAT, True))
        if self.heat_done and not self.decel_done:
            if self.n_load >= PEAK_DECEL_FRACTION * n_max_lifting():
                self.decel_done = True
                self.phase = "PEAK DECEL"
                tick.new_rows.append(self._emit(now, EVENT_DECEL, True))
                self._schedule(now + HEATSHIELD_DELAY_S, EVENT_HEATSHIELD)
        self._prev_speed = self.speed

    def _schedule(self, when, name):
        self._due.append((when, name))

    def _chain(self, when, name):
        nxt = {
            EVENT_HEATSHIELD: (IAD_DELAY_S, EVENT_IAD, "HEATSHIELD"),
            EVENT_IAD: (BACKSHELL_DELAY_S, EVENT_BACKSHELL, "IAD"),
            EVENT_BACKSHELL: (RETRO_IGNITE_DELAY_S, EVENT_RETRO_ON, "BACKSHELL"),
            EVENT_RETRO_ON: (TERMINAL_DELAY_S, EVENT_TERMINAL, "RETRO"),
            EVENT_TERMINAL: (LEGS_DELAY_S, EVENT_LEGS, "TERMINAL"),
            EVENT_LEGS: (None, None, "LEGS"),
        }
        delay, follower, phase = nxt.get(name, (None, None, None))
        if phase and not self.touchdown:
            self.phase = phase
        if name == EVENT_LEGS:
            self.sequence_done = True
        if follower is not None:
            self._schedule(when + delay, follower)

    def _mark_impact(self, now, state, tick):
        # az is Z acceleration with gravity removed. Impact is strictly below -10.
        if self.touchdown or self.touchdown_pending:
            return
        if state["lin_acc"][2] >= TOUCHDOWN_AZ:
            return
        self.touchdown_pending = True
        self.landing_t0 = now

    def _finish_sequence_for_impact(self, now, tick):
        """A short drop can cross below -10 m/s^2 before peak deceleration.

        Any missing peak callouts are issued on that same sample, and
        Touchdown Confirmed follows immediately.
        """
        if not self.touchdown_pending or self.decel_done:
            return
        if not self.heat_done:
            self.heat_done = True
            self.phase = "PEAK HEAT"
            tick.new_rows.append(self._emit(now, EVENT_HEAT, True))
        self.decel_done = True
        self.phase = "PEAK DECEL"
        tick.new_rows.append(self._emit(now, EVENT_DECEL, True))
        self._schedule(now + HEATSHIELD_DELAY_S, EVENT_HEATSHIELD)

    def _emit_touchdown(self, now, tick):
        if self.touchdown or not self.touchdown_pending:
            return
        self.touchdown = True
        self.phase = "TOUCHDOWN"
        tick.phase = "TOUCHDOWN"
        tick.touchdown_edge = True
        tick.start_countdown = True
        tick.new_rows.append(self._emit(now, EVENT_TOUCHDOWN, True))
        self._schedule(now + RETRO_SHUTDOWN_DELAY_S, EVENT_RETRO_OFF)

    def _finish_countdown(self, now, tick):
        if self.landing_t0 is None or self.post_landing_sent:
            return
        if (now - self.landing_t0) < COUNTDOWN_LEAD_S:
            return
        self.post_landing_sent = True
        tick.countdown_done = True

    def _tgo(self, state):
        if not self.fall_latched or self.touchdown:
            return None
        return time_to_touchdown(
            state["lin_pos"][2],
            state["lin_vel"][2],
            state["lin_acc"][2],
            self.ground_z,
        )

    def _faults(self, now, pressure_hpa, temp_c, tick):
        if pressure_hpa is None or temp_c is None:
            return
        p_over = pressure_hpa > P_NOMINAL_HPA + P_FAULT_DELTA_HPA
        t_over = temp_c > T_FAULT_C
        self._p_hi, self._p_lo, p_rise, p_clear = self._level(
            p_over, self._p_hi, self._p_lo, self.pressure_fault
        )
        self._t_hi, self._t_lo, t_rise, t_clear = self._level(
            t_over, self._t_hi, self._t_lo, self.temp_fault
        )
        if p_rise:
            self.pressure_fault = True
            tick.new_rows.append(self._emit(now, FAULT_PRESSURE, False))
            self._schedule_fault(now + FAULT_RESPONSE_DELAY_S, (
                FAULT_RESPONSE,
                FAULT_PRESSURE_ACTION,
            ))
        elif p_clear:
            self.pressure_fault = False
        if t_rise:
            self.temp_fault = True
            tick.new_rows.append(self._emit(now, FAULT_TEMP, False))
            self._schedule_fault(now + FAULT_RESPONSE_DELAY_S, (
                FAULT_RESPONSE,
                FAULT_TEMP_ACTION_1,
                FAULT_TEMP_ACTION_2,
            ))
        elif t_clear:
            self.temp_fault = False

    @staticmethod
    def _level(over, hi, lo, latched):
        if over:
            hi += 1
            lo = 0
        else:
            lo += 1
            hi = 0
        rise = (not latched) and hi >= FAULT_CONFIRM_SAMPLES
        clear = latched and lo >= FAULT_CONFIRM_SAMPLES
        return hi, lo, rise, clear

    def _schedule_fault(self, when, names):
        self._due.append((when, ("fault", names)))

    def _emit(self, when, name, critical):
        row = Record(when, name, critical, self.t0)
        self.records.append(row)
        return row

    def _fire_due(self, now, tick):
        if not self._due:
            return
        ready = [item for item in self._due if item[0] <= now]
        self._due = [item for item in self._due if item[0] > now]
        ready.sort(key=lambda item: item[0])
        for when, name in ready:
            if isinstance(name, tuple) and name and name[0] == "fault":
                for line in name[1]:
                    tick.new_rows.append(self._emit(when, line, False))
                continue
            tick.new_rows.append(self._emit(when, name, True))
            self._chain(when, name)


# ---------------------------------------------------------------------------
# LEDs
# ---------------------------------------------------------------------------
class LedBank:
    """Event pulse, countdown blink-then-solid, and fault lamp.

    The event pulse runs on its own thread so the IMU loop is not
    stalled. 200 ms is long enough to see; 5 ms looked like the lamp
    was never on.
    """

    def __init__(self, event_pin, countdown_pin, fault_pin, enabled=True):
        self.event_pin = event_pin
        self.countdown_pin = countdown_pin
        self.fault_pin = fault_pin
        self.gpio = None
        self.lock = threading.Lock()
        self.closed = False
        self._pulse_gen = 0
        self.countdown_mode = "off"
        self._blink_on = False
        self._blink_next = 0.0
        self.fault_on = False
        self.event_on = False
        if not enabled:
            return
        try:
            import RPi.GPIO as GPIO
        except ImportError:
            print("WARNING: RPi.GPIO not available - LEDs disabled.")
            return
        try:
            GPIO.setwarnings(False)
            GPIO.setmode(GPIO.BCM)
            for pin in (event_pin, countdown_pin, fault_pin):
                GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
            self.gpio = GPIO
            # Prove the two lamps that stay dark for most of the flight.
            GPIO.output(event_pin, GPIO.HIGH)
            GPIO.output(countdown_pin, GPIO.HIGH)
            time.sleep(0.40)
            GPIO.output(event_pin, GPIO.LOW)
            GPIO.output(countdown_pin, GPIO.LOW)
            print(
                "LED check: GPIO {} (event) and GPIO {} (countdown) flashed. "
                "Event lamp then pulses {:.0f} ms at each critical event. "
                "Countdown lamp stays off until touchdown, then blinks {} times "
                "in {:.0f} s and stays on.".format(
                    event_pin, countdown_pin, EVENT_PULSE_S * 1000.0,
                    COUNTDOWN_BLINKS, COUNTDOWN_LEAD_S,
                )
            )
        except Exception as exc:
            print("WARNING: could not set up LEDs ({}). LEDs disabled.".format(exc))

    def _write(self, pin, on):
        if self.gpio is not None and not self.closed:
            self.gpio.output(pin, self.gpio.HIGH if on else self.gpio.LOW)

    def pulse_event(self):
        with self.lock:
            if self.closed:
                return
            self._pulse_gen += 1
            gen = self._pulse_gen
            self.event_on = True
            self._write(self.event_pin, True)

        def _off(gen):
            time.sleep(EVENT_PULSE_S)
            with self.lock:
                if self.closed or gen != self._pulse_gen:
                    return
                self.event_on = False
                self._write(self.event_pin, False)

        threading.Thread(target=_off, args=(gen,), daemon=True).start()

    def set_countdown(self, mode, now=None):
        """mode is off, blink, or solid."""
        with self.lock:
            if mode == self.countdown_mode:
                return
            self.countdown_mode = mode
            if mode == "off":
                self._blink_on = False
                self._write(self.countdown_pin, False)
            elif mode == "solid":
                self._blink_on = True
                self._write(self.countdown_pin, True)
            else:
                self._blink_on = True
                now = time.perf_counter() if now is None else now
                self._blink_next = now + COUNTDOWN_BLINK_S
                self._write(self.countdown_pin, True)

    def set_fault(self, on):
        with self.lock:
            if on == self.fault_on:
                return
            self.fault_on = on
            self._write(self.fault_pin, on)

    def update(self, now):
        with self.lock:
            if self.countdown_mode != "blink" or now < self._blink_next:
                return
            self._blink_on = not self._blink_on
            self._write(self.countdown_pin, self._blink_on)
            self._blink_next = now + COUNTDOWN_BLINK_S

    def close(self):
        with self.lock:
            self.closed = True
            self.countdown_mode = "off"
            self.fault_on = False
            self.event_on = False
            if self.gpio is not None:
                try:
                    for pin in (self.event_pin, self.countdown_pin, self.fault_pin):
                        self.gpio.output(pin, self.gpio.LOW)
                    self.gpio.cleanup(
                        (self.event_pin, self.countdown_pin, self.fault_pin)
                    )
                except Exception:
                    pass
                self.gpio = None


# ---------------------------------------------------------------------------
# On-screen windows
# ---------------------------------------------------------------------------
class FlightDisplay:
    """Critical-events table, plus the touchdown countdown popup."""

    def __init__(self, enabled=True):
        self.root = None
        self.tree = None
        self.count_top = None
        self.count_label = None
        self.t_start = None
        self.shown = None
        self._closed = False
        if not enabled:
            self._print_header()
            return
        try:
            import tkinter as tk
            from tkinter import ttk
            root = tk.Tk()
            root.title(WINDOW_TITLE)
            root.geometry("860x520+20+20")
            root.configure(bg="white")
            style = ttk.Style(root)
            style.configure("Treeview", font=("TkFixedFont", 12), rowheight=26)
            style.configure("Treeview.Heading", font=("TkFixedFont", 12, "bold"))
            tree = ttk.Treeview(root, columns=("time", "event"), show="headings")
            tree.heading("time", text="Timestamp")
            tree.heading("event", text="Event")
            tree.column("time", width=180, anchor="w", stretch=False)
            tree.column("event", width=640, anchor="w")
            scroll = ttk.Scrollbar(root, orient="vertical", command=tree.yview)
            tree.configure(yscrollcommand=scroll.set)
            tree.pack(side="left", fill="both", expand=True)
            scroll.pack(side="right", fill="y")
            top = tk.Toplevel(root)
            top.title("Landing Counter")
            top.configure(bg="black")
            sw = root.winfo_screenwidth()
            top.geometry("380x200+{}+40".format(max(20, sw - 420)))
            top.attributes("-topmost", True)
            label = tk.Label(
                top, text=format_countdown(COUNTDOWN_TOTAL_MS),
                fg="red", bg="black", font=("TkFixedFont", 48, "bold"),
            )
            label.pack(expand=True, fill="both")
            top.protocol("WM_DELETE_WINDOW", top.withdraw)
            top.withdraw()
            root.update()
            self.root = root
            self.tree = tree
            self.count_top = top
            self.count_label = label
        except Exception as exc:
            print("WARNING: event window unavailable ({}).".format(exc))
            print("Critical events will be printed on this console instead.")
            self._print_header()

    @staticmethod
    def _print_header():
        print("")
        print("{:<16} {}".format("Timestamp", "Event"))
        print("{:<16} {}".format("-" * 16, "-" * 24))

    def add(self, stamp, name):
        if self.tree is None:
            print("{:<16} {}".format(stamp, name))
            return
        try:
            self.tree.insert("", "end", values=(stamp, name))
            self.tree.yview_moveto(1.0)
        except Exception:
            self.tree = None
            print("{:<16} {}".format(stamp, name))

    def start_countdown(self, now):
        if self.count_top is None or self.t_start is not None:
            return
        self.t_start = now
        try:
            self.count_top.deiconify()
            self.count_top.lift()
            self._show_count(COUNTDOWN_TOTAL_MS)
        except Exception:
            self.count_top = None

    def _show_count(self, remaining):
        self.count_label.config(text=format_countdown(remaining))
        self.shown = remaining

    def update_countdown(self, now):
        if self.count_top is None or self.t_start is None or self._closed:
            return
        try:
            remaining = countdown_remaining_ms(now - self.t_start)
            if remaining != self.shown:
                self._show_count(remaining)
        except Exception:
            self.count_top = None

    def pump(self):
        if self.root is None or self._closed:
            return
        try:
            self.root.update()
        except Exception:
            self.root = None
            self.tree = None

    def close(self):
        self._closed = True
        if self.root is not None:
            try:
                self.root.destroy()
            except Exception:
                pass
            self.root = None


# ---------------------------------------------------------------------------
# Workbook (two worksheets; CSV cannot name a tab)
# ---------------------------------------------------------------------------
def _col_letter(index):
    letters = ""
    n = index
    while n > 0:
        n, rem = divmod(n - 1, 26)
        letters = chr(65 + rem) + letters
    return letters


def _cell_xml(row_number, col_number, value):
    ref = "{}{}".format(_col_letter(col_number), row_number)
    if isinstance(value, bool):
        value = int(value)
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if isinstance(value, float):
            text = "{:.6g}".format(value)
        else:
            text = str(value)
        return '<c r="{}"><v>{}</v></c>'.format(ref, text)
    return '<c r="{}" t="inlineStr"><is><t>{}</t></is></c>'.format(
        ref, xml_escape("" if value is None else str(value))
    )


def _sheet_xml(rows):
    body = ["<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"]
    body.append(
        '<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">'
        "<sheetData>"
    )
    for r, row in enumerate(rows, start=1):
        cells = "".join(_cell_xml(r, c, value) for c, value in enumerate(row, start=1))
        body.append('<row r="{}">{}</row>'.format(r, cells))
    body.append("</sheetData></worksheet>")
    return "".join(body)


def write_workbook(path, main_rows, event_rows):
    """Write the two-tab flight log. main_rows and event_rows include headers."""
    sheet_main = _sheet_xml(main_rows)
    sheet_events = _sheet_xml(event_rows)
    content_types = """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="xml" ContentType="application/xml"/>
  <Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>
  <Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>
  <Override PartName="/xl/worksheets/sheet2.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>
</Types>
"""
    root_rels = """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/>
</Relationships>
"""
    workbook = """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">
  <sheets>
    <sheet name="{main}" sheetId="1" r:id="rId1"/>
    <sheet name="{events}" sheetId="2" r:id="rId2"/>
  </sheets>
</workbook>
""".format(main=xml_escape(SHEET_MAIN), events=xml_escape(SHEET_EVENTS))
    workbook_rels = """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet1.xml"/>
  <Relationship Id="rId2" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet2.xml"/>
</Relationships>
"""
    tmp = path + ".tmp"
    with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", root_rels)
        zf.writestr("xl/workbook.xml", workbook)
        zf.writestr("xl/_rels/workbook.xml.rels", workbook_rels)
        zf.writestr("xl/worksheets/sheet1.xml", sheet_main)
        zf.writestr("xl/worksheets/sheet2.xml", sheet_events)
    os.replace(tmp, path)


class FlightWorkbook:
    def __init__(self, path):
        self.path = path
        self.main_rows = [list(MAIN_HEADER)]
        self.event_rows = [["Timestamp", "Delta_t_ms", "Event"]]
        self._lock = threading.Lock()

    def add_main(self, row):
        with self._lock:
            self.main_rows.append(row)

    def add_event(self, record):
        with self._lock:
            self.event_rows.append([record.stamp, record.dt_ms, record.name])

    def save(self):
        with self._lock:
            main = list(self.main_rows)
            events = list(self.event_rows)
        write_workbook(self.path, main, events)

    def save_touchdown_copy(self, path):
        """Main Console columns A-Q only. The events tab is unchanged."""
        with self._lock:
            main = [list(row[:TOUCHDOWN_MAIL_COLUMNS]) for row in self.main_rows]
            events = [list(row) for row in self.event_rows]
        write_workbook(path, main, events)


# ---------------------------------------------------------------------------
# Email
# ---------------------------------------------------------------------------
def gmail_app_password():
    """App passwords are 16 letters. Google prints them in four groups."""
    raw = os.environ.get("EDL_SMTP_PASS", "")
    return raw.strip().strip("'\"").replace(" ", "")


def mailed_with_workbook(name):
    """Entry and Touchdown Confirmed are the emails that carry a workbook."""
    return name in (EVENT_ENTRY, EVENT_TOUCHDOWN)


def email_body(record):
    """Critical-event mail. Delta_t_ms stays in the workbook only.

    Atmospheric Entry Initiated and Touchdown Confirmed also carry the
    live console block stored on record.detail. Time-to-go stays on the
    console and is left out of the email.
    """
    text_parts = []
    for earlier in getattr(record, "lead_events", None) or []:
        text_parts.append("Timestamp: {stamp}\nEvent: {name}".format(
            stamp=earlier.stamp, name=earlier.name
        ))
    text_parts.append("Timestamp: {stamp}\nEvent: {name}".format(
        stamp=record.stamp, name=record.name
    ))
    text = "\n".join(text_parts) + "\n"
    if record.detail:
        lines = []
        for line in record.detail.splitlines():
            if " | tgo " in line:
                line = line.split(" | tgo ", 1)[0]
            lines.append(line)
        text += "\n{}\n".format("\n".join(lines))
    return text


class Mailer:
    """Send each critical event without blocking the IMU loop."""

    def __init__(self, enabled=True):
        self.enabled = False
        self._queue = queue.Queue()
        self._thread = None
        self._warned = False
        if not enabled:
            return
        password = gmail_app_password()
        if not password:
            print(
                "Email is not configured (missing EDL_SMTP_PASS). Events are still shown "
                "and logged. Set EDL_SMTP_PASS to the Gmail app password for {} so "
                "Atmospheric Entry Initiated and Touchdown Confirmed are sent from that "
                "account to itself.".format(MAIL_TO)
            )
            return
        if len(password) != 16:
            print(
                "WARNING: EDL_SMTP_PASS is {} characters. A Gmail app password is 16 "
                "letters with the spaces removed.".format(len(password))
            )
        self.enabled = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def send_record(self, record, paths=None):
        record.attachments = [path for path in (paths or []) if path and os.path.isfile(path)]
        if not self.enabled:
            if record.name == EVENT_TOUCHDOWN:
                print(
                    "Touchdown Confirmed email was not sent. The Excel log is saved on this Pi."
                )
            else:
                print("{} email was not sent.".format(record.name))
            return
        if record.attachments:
            print("Sending {} with the Excel log.".format(record.name))
        else:
            print("Sending {}.".format(record.name))
        self._queue.put(record)

    def _worker(self):
        while True:
            record = self._queue.get()
            if record is None:
                return
            try:
                self._send(record)
            except Exception as exc:
                if not self._warned:
                    self._warned = True
                    print("WARNING: event email failed ({}). Later events still log.".format(exc))
                    if "unexpectedly closed" in str(exc):
                        print(
                            "Gmail closed the connection before login. A campus or guest "
                            "network often blocks ports 587 and 465. Connect the Pi to a "
                            "phone hotspot and run the script again. The flight log is still saved."
                        )

    def _send(self, record):
        password = gmail_app_password()
        message = EmailMessage()
        message["Subject"] = record.subject or "EDL critical event: {}".format(record.name)
        message["From"] = MAIL_TO
        message["To"] = MAIL_TO
        message.set_content(email_body(record))
        for path in getattr(record, "attachments", None) or []:
            with open(path, "rb") as handle:
                payload = handle.read()
            subtype = "vnd.openxmlformats-officedocument.spreadsheetml.sheet"
            message.add_attachment(
                payload,
                maintype="application",
                subtype=subtype,
                filename=os.path.basename(path),
            )
        context = ssl.create_default_context()
        errors = []
        # The Pi hostname often makes Gmail drop the session during EHLO.
        # "localhost" is a name Gmail accepts.
        try:
            with smtplib.SMTP(SMTP_HOST, SMTP_PORT, timeout=20, local_hostname="localhost") as smtp:
                smtp.ehlo("localhost")
                smtp.starttls(context=context)
                smtp.ehlo("localhost")
                smtp.login(MAIL_TO, password)
                smtp.send_message(message)
            return
        except Exception as exc:
            errors.append("port 587: {}".format(exc))
        try:
            with smtplib.SMTP_SSL(
                SMTP_HOST, 465, timeout=20, context=context, local_hostname="localhost"
            ) as smtp:
                smtp.ehlo("localhost")
                smtp.login(MAIL_TO, password)
                smtp.send_message(message)
            return
        except Exception as exc:
            errors.append("port 465: {}".format(exc))
        raise RuntimeError("; ".join(errors))

    def close(self):
        if not self.enabled or self._thread is None:
            return
        self._queue.put(None)
        self._thread.join(timeout=60.0)


# ---------------------------------------------------------------------------
# Hardware readers
# ---------------------------------------------------------------------------
def configure_mpu6050(sensor):
    accel_ranges = {
        2: sensor.ACCEL_RANGE_2G,
        4: sensor.ACCEL_RANGE_4G,
        8: sensor.ACCEL_RANGE_8G,
        16: sensor.ACCEL_RANGE_16G,
    }
    gyro_ranges = {
        250: sensor.GYRO_RANGE_250DEG,
        500: sensor.GYRO_RANGE_500DEG,
        1000: sensor.GYRO_RANGE_1000DEG,
        2000: sensor.GYRO_RANGE_2000DEG,
    }
    sensor.set_accel_range(accel_ranges[ACCEL_RANGE_G])
    sensor.set_gyro_range(gyro_ranges[GYRO_RANGE_DPS])
    if hasattr(sensor, "set_filter_range"):
        sensor.set_filter_range(DLPF_CODE_98HZ)


def open_mpu6050(address, bus):
    try:
        from mpu6050 import mpu6050
    except ImportError as exc:
        raise SystemExit(
            "Missing mpu6050 library. Run:\n"
            "  sudo apt install -y python3-smbus i2c-tools\n"
            "  pip3 install mpu6050-raspberrypi"
        ) from exc
    try:
        sensor = mpu6050(address, bus=bus)
        configure_mpu6050(sensor)
        return sensor
    except Exception as exc:
        raise SystemExit(
            "Failed to initialize MPU-6050 at 0x{:02X} on I2C bus {}.\n"
            "Check SDA Pin 3, SCL Pin 5, 3V3 Pin 1, GND Pin 6 with `sudo i2cdetect -y 1`.".format(
                address, bus
            )
        ) from exc


def open_bmp280(address, sea_level_hpa):
    try:
        import board
        import adafruit_bmp280
    except ImportError as exc:
        raise SystemExit(
            "Missing Adafruit BMP280 library. Run:\n"
            "  pip3 install adafruit-circuitpython-bmp280"
        ) from exc
    try:
        i2c = board.I2C()
        bmp = adafruit_bmp280.Adafruit_BMP280_I2C(i2c, address=address)
        bmp.sea_level_pressure = sea_level_hpa
        return bmp
    except Exception as exc:
        raise SystemExit(
            "Failed to initialize BMP280 at 0x{:02X}.\n"
            "Check 3V3 Pin 1, GND, SDA Pin 3, SCL Pin 5 with `sudo i2cdetect -y 1`.".format(
                address
            )
        ) from exc


def read_mpu6050(sensor):
    accel = sensor.get_accel_data(g=False)
    gyro = sensor.get_gyro_data()
    specific_force = (accel["x"], accel["y"], accel["z"])
    omega = (
        math.radians(gyro["x"]),
        math.radians(gyro["y"]),
        math.radians(gyro["z"]),
    )
    return specific_force, omega


def read_bmp280(bmp, baseline_alt_m=0.0):
    pressure_hpa = bmp.pressure
    temp_c = bmp.temperature
    est_alt_m = bmp.altitude
    return {
        "pressure_hpa": pressure_hpa,
        "temp_c": temp_c,
        "est_alt_m": est_alt_m,
        "rel_alt_m": est_alt_m - baseline_alt_m,
    }


# ---------------------------------------------------------------------------
# Console, calibration, logging loop
# ---------------------------------------------------------------------------
def console_motion(az):
    """First word on the time row.

    az is world-frame Z acceleration with gravity removed.
    STILL is near zero on that axis, whether or not the package is rotating.
    MOVING is every other reading at or above -10 m/s^2, including free fall
    near -9.81 m/s^2 and any positive acceleration.
    IMPACT is the first reading strictly below -10 m/s^2.
    """
    if az < TOUCHDOWN_AZ:
        return "IMPACT"
    if abs(az) <= STILL_AZ_MPS2:
        return "STILL"
    return "MOVING"


def format_telemetry(t, state, bmp_data, tick):
    a, v, p = state["lin_acc"], state["lin_vel"], state["lin_pos"]
    ang = state["ang_disp"]
    motion = console_motion(a[2])
    tgo = "n/a" if tick.tgo is None else "{:.3f} s".format(tick.tgo)
    return (
        "t={:7.3f} s  [{} | {}]\n"
        "  {:<19}{:>9} {:>9} {:>9}\n"
        "  lin acc   m/s^2    {:+9.3f} {:+9.3f} {:+9.3f}\n"
        "  lin vel   m/s      {:+9.3f} {:+9.3f} {:+9.3f}\n"
        "  lin disp  m        {:+9.3f} {:+9.3f} {:+9.3f}\n"
        "  ang disp  deg      {:+9.2f} {:+9.2f} {:+9.2f}\n"
        "  bmp280             P={:7.2f} hPa | T={:5.2f} C | rel {:+6.2f} m\n"
        "  entry              V={:7.1f} m/s | tgo {}"
    ).format(
        t, motion, tick.phase,
        "Axes", "x", "y", "z",
        a[0], a[1], a[2],
        v[0], v[1], v[2],
        p[0], p[1], p[2],
        math.degrees(ang[0]), math.degrees(ang[1]), math.degrees(ang[2]),
        bmp_data["pressure_hpa"], bmp_data["temp_c"], bmp_data["rel_alt_m"],
        tick.entry_speed, tgo,
    )


def main_row(t, state, bmp_data, tick, shown):
    a, v, p = state["lin_acc"], state["lin_vel"], state["lin_pos"]
    ang = state["ang_disp"]
    tgo = "" if tick.tgo is None else round(tick.tgo, 4)
    return [
        round(t, 4), tick.phase,
        round(a[0], 4), round(a[1], 4), round(a[2], 4),
        round(v[0], 4), round(v[1], 4), round(v[2], 4),
        round(p[0], 4), round(p[1], 4), round(p[2], 4),
        round(math.degrees(ang[0]), 3),
        round(math.degrees(ang[1]), 3),
        round(math.degrees(ang[2]), 3),
        round(bmp_data["pressure_hpa"], 2),
        round(bmp_data["temp_c"], 2),
        round(bmp_data["rel_alt_m"], 3),
        int(state["freefall"]),
        round(tick.entry_speed, 2),
        round(tick.heat_flux, 2),
        round(tick.load_factor, 4),
        tgo,
        int(shown),
    ]


def publish(record, display, workbook, leds):
    display.add(record.stamp, record.name)
    workbook.add_event(record)
    print("{:<16} {}".format(record.stamp, record.name))
    if record.critical:
        leds.pulse_event()


def hold_views(display):
    """Leave the terminal and the critical-events window up after logging stops."""
    print("")
    print("Logging has stopped. This console stays as it is.")
    print("The {} window and the Landing Counter stay open.".format(WINDOW_TITLE))
    print("Close the {} window to exit.".format(WINDOW_TITLE))
    root = display.root
    if root is None:
        try:
            input("Press Enter to exit. ")
        except (EOFError, KeyboardInterrupt):
            print("")
        return
    while True:
        try:
            root.update()
            time.sleep(0.05)
        except KeyboardInterrupt:
            print("Close the {} window to exit.".format(WINDOW_TITLE))
        except Exception:
            break


def calibrate_sensors(mpu, bmp, seconds):
    print("Hold the package still for {:.1f} s to calibrate the MPU-6050 and BMP280...".format(seconds))
    time.sleep(0.3)
    forces = []
    rates = []
    alt_samples = []
    t_end = time.perf_counter() + seconds
    next_bmp = 0.0
    while time.perf_counter() < t_end:
        now = time.perf_counter()
        f, w = read_mpu6050(mpu)
        forces.append(f)
        rates.append(w)
        if now >= next_bmp:
            alt_samples.append(bmp.altitude)
            next_bmp = now + 0.1
    if len(forces) < 10:
        raise RuntimeError("Calibration collected too few MPU-6050 samples. Check I2C wiring.")
    mean_f = vmean(forces)
    mean_w = vmean(rates)
    f_mag = vnorm(mean_f)
    if f_mag < 0.5 * GRAVITY:
        raise RuntimeError(
            "Accelerometer magnitude is {:.2f} m/s^2 during calibration (expected ~9.81).".format(f_mag)
        )
    accel_bias = vsub(mean_f, vscale(vnormalize(mean_f), GRAVITY))
    baseline_alt_m = sum(alt_samples) / len(alt_samples) if alt_samples else bmp.altitude
    print("Calibration complete ({} IMU samples, {} baro samples):".format(
        len(forces), len(alt_samples)
    ))
    print("  Gyro bias  (rad/s): {:+.5f} {:+.5f} {:+.5f}".format(*mean_w))
    print("  Accel bias (m/s^2): {:+.4f} {:+.4f} {:+.4f}".format(*accel_bias))
    print("  Baseline altitude : {:.2f} m\n".format(baseline_alt_m))
    return accel_bias, mean_w, vsub(mean_f, accel_bias), baseline_alt_m


def _send_touchdown_mail(workbook, mailer, record, director):
    """Mail Touchdown Confirmed as soon as it is printed, with columns A-Q."""
    try:
        workbook.save()
    except Exception as exc:
        print("WARNING: could not write the workbook for the touchdown email ({}).".format(exc))
    folder = tempfile.mkdtemp(prefix="edl-touchdown-")
    path = os.path.join(folder, os.path.basename(os.path.abspath(workbook.path)))
    try:
        workbook.save_touchdown_copy(path)
    except Exception as exc:
        print("WARNING: could not trim the touchdown workbook ({}).".format(exc))
        path = os.path.abspath(workbook.path)
        try:
            os.rmdir(folder)
        except OSError:
            pass
        folder = None
    mailer.send_record(record, [path])
    director.touchdown_mail_dir = folder


def _send_post_landing_mail(mailer, director, elapsed, state, bmp_data, tick):
    """Mail the 10 s counter completion with the live console block and no file."""
    record = Record(director.t0 + elapsed, EVENT_POST_LANDING, False, director.t0)
    record.subject = POST_LANDING_SUBJECT
    record.detail = format_telemetry(elapsed, state, bmp_data, tick)
    record.lead_events = [
        row for row in director.records if row.name == EVENT_RETRO_OFF
    ]
    print("{:<16} {}".format(record.stamp, record.name))
    mailer.send_record(record)


def run_logger(mpu, bmp, workbook, display, leds, mailer, calibrate_s, duration,
               bmp_interval, drop_height_m, stop):
    accel_bias, gyro_bias, f_align, baseline_alt_m = calibrate_sensors(mpu, bmp, calibrate_s)
    est = InertialEstimator()
    est.align(f_align)
    director = EventDirector(drop_height_m=drop_height_m)
    bmp_data = read_bmp280(bmp, baseline_alt_m)

    print("Lifting-body entry  Ve={:.0f} m/s  gamma={:.1f} deg  L/D={:.2f}  beta={:.0f} kg/m^2".format(
        VE_MPS, GAMMA_DEG, LIFT_DRAG, BETA_KG_M2
    ))
    print("  Peak heat when V falls through {:.0f} m/s (0.816 Ve).".format(V_PEAK_HEAT))
    print("  Peak deceleration when load factor reaches {:.2f} (95% of n_max={:.2f}).".format(
        PEAK_DECEL_FRACTION * n_max_lifting(), n_max_lifting()
    ))
    print("  Ballistic reference n_max at this gamma: {:.2f} g (Allen-Eggers, not the live trigger).".format(
        ballistic_peak_decel_g()
    ))
    print("Drop height {:.2f} m ({:.0f} ft). Landing counter runs {:.0f} s after Touchdown Confirmed.".format(
        drop_height_m, drop_height_m / 0.3048, COUNTDOWN_LEAD_S
    ))
    print("Touchdown and IMPACT when Z acceleration, gravity removed, is < {:+.1f} m/s^2.".format(TOUCHDOWN_AZ))
    print("Pressure fault if P > {:.2f} hPa. Temperature fault if T > {:.1f} C.".format(
        P_NOMINAL_HPA + P_FAULT_DELTA_HPA, T_FAULT_C
    ))
    print("Release the package when the critical-events window shows T0.\n")

    t0 = time.perf_counter()
    f_raw, w_raw = read_mpu6050(mpu)
    state0 = est.update(vsub(f_raw, accel_bias), vsub(w_raw, gyro_bias), t0)
    opening = director.start(t0)
    opening_tick = Tick()
    opening_tick.phase = director.phase
    opening_tick.entry_speed = director.speed
    opening_tick.heat_flux = director.heat
    opening_tick.load_factor = director.n_load
    opening.detail = format_telemetry(0.0, state0, bmp_data, opening_tick)
    publish(opening, display, workbook, leds)
    mailer.send_record(opening)
    display.pump()

    next_bmp = t0
    next_print = t0
    next_ui = t0
    try:
        while True:
            if stop["flag"]:
                print("\nLogging stopped by user.")
                break
            now = time.perf_counter()
            elapsed = now - t0
            if duration > 0.0 and elapsed >= duration:
                break

            bmp_fresh = False
            if now >= next_bmp:
                bmp_data = read_bmp280(bmp, baseline_alt_m)
                bmp_fresh = True
                next_bmp = now + bmp_interval

            f_raw, w_raw = read_mpu6050(mpu)
            state = est.update(vsub(f_raw, accel_bias), vsub(w_raw, gyro_bias), now)
            tick = director.update(
                now, state,
                bmp_data["pressure_hpa"], bmp_data["temp_c"], bmp_data["rel_alt_m"],
                bmp_fresh,
            )
            for record in tick.new_rows:
                if record.name == EVENT_TOUCHDOWN:
                    record.detail = format_telemetry(elapsed, state, bmp_data, tick)
                publish(record, display, workbook, leds)
                if record.name == EVENT_TOUCHDOWN:
                    _send_touchdown_mail(workbook, mailer, record, director)

            if tick.start_countdown:
                print("Landing counter open for {:.0f} s after Touchdown Confirmed.".format(
                    COUNTDOWN_LEAD_S
                ))
                display.start_countdown(now)
                leds.set_countdown("blink", now)
            if tick.countdown_done:
                leds.set_countdown("solid", now)
                _send_post_landing_mail(mailer, director, elapsed, state, bmp_data, tick)

            leds.set_fault(tick.fault_on)
            leds.update(now)
            display.update_countdown(now)
            if tick.new_rows or now >= next_ui:
                display.pump()
                next_ui = now + 0.05

            shown = now >= next_print
            workbook.add_main(main_row(elapsed, state, bmp_data, tick, shown))
            if shown:
                print(format_telemetry(elapsed, state, bmp_data, tick))
                print("")
                next_print = now + PRINT_INTERVAL_SEC
    except KeyboardInterrupt:
        print("\nLogging stopped by user.")
    except OSError as exc:
        print("\nI/O error during logging: {}".format(exc))
    return director


# ---------------------------------------------------------------------------
# Self-test
# ---------------------------------------------------------------------------
def _check(name, ok, detail):
    if not ok:
        raise AssertionError("{}: {}".format(name, detail))
    print("  pass  {}  ({})".format(name, detail))


def _synth_state(t, drop_height, impact_t):
    """Ideal free fall from rest, then a +Z reading at or below -10 m/s^2."""
    if t < impact_t:
        z = -0.5 * GRAVITY * t * t
        vz = -GRAVITY * t
        az = -GRAVITY
        freefall = t > 0.0
        specific = (0.0, 0.0, 0.0)
    else:
        z = -drop_height
        vz = 0.0
        az = -25.0
        freefall = False
        specific = (0.0, 0.0, GRAVITY + az)
    return {
        "lin_acc": (0.0, 0.0, az),
        "lin_vel": (0.0, 0.0, vz),
        "lin_pos": (0.0, 0.0, z),
        "ang_disp": (0.0, 0.0, 0.0),
        "freefall": freefall,
        "stationary": False,
        "specific_force": specific,
    }


def _fly_drop():
    director = EventDirector()
    impact_t = math.sqrt(2.0 * DROP_HEIGHT_M / GRAVITY)
    rows = director.start(0.0)
    collected = [rows]
    countdown_t = None
    post_t = None
    dt = 0.005
    t = 0.0
    while t < impact_t + COUNTDOWN_LEAD_S + 0.05:
        t += dt
        state = _synth_state(t, DROP_HEIGHT_M, impact_t)
        fresh = abs((t / dt) % 10) < 0.5
        tick = director.update(t, state, P_NOMINAL_HPA, T_NOMINAL_C, state["lin_pos"][2], fresh)
        collected.extend(tick.new_rows)
        if tick.start_countdown and countdown_t is None:
            countdown_t = t
        if tick.countdown_done and post_t is None:
            post_t = t
    return director, collected, countdown_t, impact_t, post_t


def run_self_test():
    print("Self-test")
    g = GRAVITY
    dt = 0.01
    est = InertialEstimator()
    est.align((0.0, 0.0, g))
    t = 0.0
    fall_t = 1.0
    state = est.update((0.0, 0.0, g), (0.0, 0.0, 0.0), t)
    for _ in range(int(fall_t / dt)):
        t += dt
        state = est.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), t)
    _check("freefall acc", abs(state["lin_acc"][2] + g) < 1e-6, "az={:.5f}".format(state["lin_acc"][2]))
    _check("freefall vel", abs(state["lin_vel"][2] + g * fall_t) < 1e-6, "vz={:.5f}".format(state["lin_vel"][2]))
    _check(
        "freefall pos",
        abs(state["lin_pos"][2] + 0.5 * g * fall_t * fall_t) < 1e-6,
        "pz={:.5f}".format(state["lin_pos"][2]),
    )
    late = InertialEstimator()
    late.align((0.0, 0.0, g))
    late.update((0.0, 0.0, g), (0.0, 0.0, 0.0), 0.0)
    late_state = late.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.40)
    _check("late sample still freefall", late_state["freefall"], "dt skipped, flag kept")

    _check("heat speed ratio", abs(V_PEAK_HEAT / VE_MPS - 0.816) < 1e-12, "{:.3f} Ve".format(V_PEAK_HEAT / VE_MPS))
    _check("n_max", abs(n_max_lifting() - 1.0) < 1e-12, "{:.3f}".format(n_max_lifting()))
    v_heat = entry_speed((TAU_ENTRY - glide_tau(V_PEAK_HEAT)) / GLIDE_TIME_SCALE)
    _check("entry speed at peak heat", abs(v_heat - V_PEAK_HEAT) < 5.0, "{:.1f} m/s".format(v_heat))
    v_decel = entry_speed(T_PEAK_DECEL_DROP_S)
    _check("entry speed at peak decel", abs(v_decel - V_PEAK_DECEL) < 5.0, "{:.1f} m/s".format(v_decel))
    _check(
        "heat before decel",
        (TAU_ENTRY - glide_tau(V_PEAK_HEAT)) / GLIDE_TIME_SCALE < T_PEAK_DECEL_DROP_S,
        "scaled glide",
    )
    q_peak = heat_flux(V_PEAK_HEAT)
    _check("heat flux positive", q_peak > 1.0e4, "{:.0f} W/m^2".format(q_peak))
    _check(
        "load factor at decel",
        abs(load_factor(V_PEAK_DECEL) - PEAK_DECEL_FRACTION) < 1e-6,
        "{:.3f}".format(load_factor(V_PEAK_DECEL)),
    )
    _check(
        "ballistic gamma term",
        ballistic_peak_decel_g() > 1.0,
        "{:.2f} g at gamma {:.1f} deg".format(ballistic_peak_decel_g(), GAMMA_DEG),
    )

    t_fall = math.sqrt(2.0 * DROP_HEIGHT_M / g)
    _check("drop time", 0.25 < t_fall < 0.32, "{:.3f} s from {:.2f} m".format(t_fall, DROP_HEIGHT_M))
    _check("tgo at rest", time_to_touchdown(0.0, 0.0, 0.0, -DROP_HEIGHT_M) is None, "held still")
    tgo0 = time_to_touchdown(0.0, 0.0, -g, -DROP_HEIGHT_M)
    _check("tgo at release", abs(tgo0 - t_fall) < 1e-6, "{:.3f} s".format(tgo0))
    lead = 0.100
    te = t_fall - lead
    tgo = time_to_touchdown(-0.5 * g * te * te, -g * te, -g, -DROP_HEIGHT_M)
    _check("tgo 100 ms out", abs(tgo - lead) < 1e-6, "{:.3f} s".format(tgo))
    _check(
        "countdown steps",
        [countdown_remaining_ms(x) for x in (0.0, 1.001, 5.001, 9.001, 9.901, 10.001)]
        == [10000, 9000, 5000, 1000, 100, 0],
        "10000 to 0",
    )
    _check(
        "countdown readout",
        format_countdown(10000) == "10.0 s"
        and format_countdown(9900) == "9.9 s"
        and format_countdown(0) == "0.0 s",
        format_countdown(10000),
    )
    _check(
        "countdown blinks",
        COUNTDOWN_BLINKS == 10 and abs(COUNTDOWN_BLINK_S - 0.5) < 1e-9,
        "{:.0f} blinks, {:.0f} ms on/off".format(COUNTDOWN_BLINKS, COUNTDOWN_BLINK_S * 1000.0),
    )
    _check(
        "motion still",
        console_motion(0.0) == "STILL" and console_motion(-0.8) == "STILL",
        "near zero az",
    )
    _check("motion freefall", console_motion(-GRAVITY) == "MOVING", "{:.2f}".format(-GRAVITY))
    _check("motion below impact", console_motion(-9.9) == "MOVING" and console_motion(10.0) == "MOVING", "-9.9 and +10")
    _check(
        "motion impact",
        console_motion(-10.0) == "MOVING"
        and console_motion(-10.01) == "IMPACT"
        and console_motion(-25.0) == "IMPACT",
        "az < -10",
    )
    _check("stamp T0", format_stamp(0.0) == "T0", format_stamp(0.0))
    _check("stamp delta", format_stamp(0.2104) == "T0 + 0.210 s", format_stamp(0.2104))

    held = _synth_state(0.0, DROP_HEIGHT_M, 1.0)
    held["lin_acc"] = (-0.028, 0.016, -0.030)
    bmp = {"pressure_hpa": 956.68, "temp_c": 24.54, "rel_alt_m": -0.11}
    hold_tick = Tick()
    hold_tick.phase = "HOLD"
    entry = Record(0.0, EVENT_ENTRY, True, 0.0)
    entry.detail = format_telemetry(0.0, held, bmp, hold_tick)
    entry_mail = email_body(entry)
    _check(
        "entry email",
        "Delta_t_ms" not in entry_mail
        and "Timestamp: T0\nEvent: Atmospheric Entry Initiated\n" in entry_mail
        and "[STILL | HOLD]" in entry_mail
        and "lin acc" in entry_mail
        and "bmp280" in entry_mail
        and "V=" in entry_mail
        and "q=" not in entry_mail
        and "tgo" not in entry_mail,
        "console block, no q n tgo",
    )
    other_mail = email_body(Record(0.2104, EVENT_HEAT, True, 0.0))
    _check(
        "other email",
        other_mail == "Timestamp: T0 + 0.210 s\nEvent: Peak Heat Flux (max. Q)\n"
        and "lin acc" not in other_mail,
        "timestamp and event only",
    )
    impact = _synth_state(1.32, DROP_HEIGHT_M, 1.32)
    td_tick = Tick()
    td_tick.phase = "TOUCHDOWN"
    td_tick.entry_speed = 6702.3
    td_tick.heat_flux = 485917.5
    td_tick.load_factor = 0.281
    touch = Record(3.579, EVENT_TOUCHDOWN, True, 0.0)
    touch.detail = format_telemetry(3.579, impact, bmp, td_tick)
    touch_mail = email_body(touch)
    _check(
        "touchdown email",
        "Delta_t_ms" not in touch_mail
        and "Event: Touchdown Confirmed\n" in touch_mail
        and "[IMPACT | TOUCHDOWN]" in touch_mail
        and "lin vel" in touch_mail
        and "ang disp" in touch_mail
        and "entry" in touch_mail
        and "V=" in touch_mail
        and "q=" not in touch_mail
        and "tgo" not in touch_mail,
        "impact block, no q n tgo",
    )

    director, rows, countdown_t, impact_t, post_t = _fly_drop()
    names = [row.name for row in rows]
    expected = [
        EVENT_ENTRY, EVENT_HEAT, EVENT_DECEL, EVENT_TOUCHDOWN, EVENT_RETRO_OFF,
        EVENT_HEATSHIELD, EVENT_IAD, EVENT_BACKSHELL, EVENT_RETRO_ON,
        EVENT_TERMINAL, EVENT_LEGS,
    ]
    _check("event order", names == expected, " | ".join(names))
    _check("opening stamp", rows[0].stamp == "T0", rows[0].stamp)
    times = {row.name: row.dt for row in rows}
    _check("heat after entry", 0.05 < times[EVENT_HEAT] < 0.45, "{:.3f} s".format(times[EVENT_HEAT]))
    _check(
        "decel after heat",
        times[EVENT_HEAT] + 0.02 < times[EVENT_DECEL] < 0.50,
        "{:.3f} s".format(times[EVENT_DECEL]),
    )
    _check(
        "heatshield delay",
        abs((times[EVENT_HEATSHIELD] - times[EVENT_DECEL]) - HEATSHIELD_DELAY_S) < 0.02,
        "{:.3f} s".format(times[EVENT_HEATSHIELD] - times[EVENT_DECEL]),
    )
    _check(
        "IAD after heatshield",
        abs((times[EVENT_IAD] - times[EVENT_HEATSHIELD]) - IAD_DELAY_S) < 0.02
        and times[EVENT_IAD] < times[EVENT_BACKSHELL],
        "{:.3f} s".format(times[EVENT_IAD] - times[EVENT_HEATSHIELD]),
    )
    _check(
        "landing counter at impact",
        countdown_t is not None and abs(countdown_t - impact_t) < 0.03,
        "opened {:.3f} impact {:.3f}".format(countdown_t or -1, impact_t),
    )
    _check(
        "touchdown at impact",
        countdown_t is not None
        and abs(times[EVENT_TOUCHDOWN] - impact_t) < 0.03
        and abs(times[EVENT_TOUCHDOWN] - countdown_t) < 0.01,
        "impact {:.3f} touchdown {:.3f}".format(impact_t, times[EVENT_TOUCHDOWN]),
    )
    _check(
        "post landing after 10 s",
        post_t is not None
        and abs((post_t - times[EVENT_TOUCHDOWN]) - COUNTDOWN_LEAD_S) < 0.04
        and director.phase == "TOUCHDOWN",
        "touchdown {:.3f} post {:.3f}".format(times[EVENT_TOUCHDOWN], post_t or -1),
    )
    _check(
        "retro 10 ms later",
        abs((times[EVENT_RETRO_OFF] - times[EVENT_TOUCHDOWN]) - RETRO_SHUTDOWN_DELAY_S) < 0.02,
        "{:.4f} s".format(times[EVENT_RETRO_OFF] - times[EVENT_TOUCHDOWN]),
    )
    _check("eleven critical", sum(1 for row in rows if row.critical) == 11, str(len(rows)))

    early = EventDirector()
    early.start(0.0)
    caught = _synth_state(0.0, DROP_HEIGHT_M, 1.0)
    caught["freefall"] = False
    caught["lin_acc"] = (0.0, 0.0, -12.0)
    caught["lin_pos"] = (0.0, 0.0, 0.0)
    early_names = []
    t_early = 0.0
    while t_early < COUNTDOWN_LEAD_S + 0.05:
        t_early += 0.005
        early_tick = early.update(t_early, caught, P_NOMINAL_HPA, T_NOMINAL_C, 0.0, False)
        early_names.extend(row.name for row in early_tick.new_rows)
    _check(
        "touchdown on the impact sample",
        early_names[:3] == [EVENT_HEAT, EVENT_DECEL, EVENT_TOUCHDOWN]
        and early_names.index(EVENT_RETRO_OFF) > early_names.index(EVENT_TOUCHDOWN)
        and early.phase == "TOUCHDOWN",
        " | ".join(early_names[:4]),
    )

    # Faults after the landing, the way the bench demo is run.
    t = impact_t + 0.2
    state = _synth_state(t, DROP_HEIGHT_M, impact_t)
    director.update(t, state, P_NOMINAL_HPA + 5.0, T_NOMINAL_C, state["lin_pos"][2], True)
    t += 0.1
    tick = director.update(t, state, P_NOMINAL_HPA + 5.0, T_NOMINAL_C, state["lin_pos"][2], True)
    fault_names = [row.name for row in tick.new_rows]
    _check("pressure fault", fault_names == [FAULT_PRESSURE], str(fault_names))
    _check("fault lamp", tick.fault_on, "pressure")
    detect_t = t
    t = detect_t + FAULT_RESPONSE_DELAY_S
    tick = director.update(t, state, P_NOMINAL_HPA + 5.0, T_NOMINAL_C, state["lin_pos"][2], False)
    response = [row.name for row in tick.new_rows]
    _check(
        "pressure response",
        response == [FAULT_RESPONSE, FAULT_PRESSURE_ACTION],
        " | ".join(response),
    )
    _check(
        "pressure response delay",
        abs(tick.new_rows[0].dt - (detect_t + FAULT_RESPONSE_DELAY_S)) < 1e-9,
        tick.new_rows[0].stamp,
    )
    director.update(t, state, P_NOMINAL_HPA, T_NOMINAL_C, state["lin_pos"][2], True)
    t += 0.1
    tick = director.update(t, state, P_NOMINAL_HPA, T_NOMINAL_C, state["lin_pos"][2], True)
    _check("pressure cleared", not tick.fault_on, "lamp off")

    hot = T_FAULT_C + 1.0
    director.update(t, state, P_NOMINAL_HPA, hot, state["lin_pos"][2], True)
    t += 0.1
    tick = director.update(t, state, P_NOMINAL_HPA, hot, state["lin_pos"][2], True)
    _check("temp fault", [row.name for row in tick.new_rows] == [FAULT_TEMP], "detected")
    detect_t = t
    t = detect_t + FAULT_RESPONSE_DELAY_S
    tick = director.update(t, state, P_NOMINAL_HPA, hot, state["lin_pos"][2], False)
    _check(
        "temp response",
        [row.name for row in tick.new_rows] == [FAULT_RESPONSE, FAULT_TEMP_ACTION_1, FAULT_TEMP_ACTION_2],
        " | ".join(row.name for row in tick.new_rows),
    )

    # A pressure spike far from the IMU must not advance the entry.
    quiet = EventDirector()
    quiet.start(0.0)
    held = _synth_state(0.0, DROP_HEIGHT_M, impact_t)
    held["freefall"] = False
    held["lin_acc"] = (0.0, 0.0, 0.0)
    held["lin_pos"] = (0.0, 0.0, 0.0)
    for _ in range(5):
        quiet.update(1.0, held, 1200.0, T_NOMINAL_C, -500.0, True)
    _check("squeeze ignored while held", not quiet.heat_done and quiet.pressure_fault, "fault only")

    import tempfile
    fd, path = tempfile.mkstemp(suffix=".xlsx")
    os.close(fd)
    try:
        book = FlightWorkbook(path)
        book.add_event(rows[0])
        book.add_event(rows[1])
        book.add_main([0.0, "HOLD"] + [0] * (len(MAIN_HEADER) - 2))
        book.save()
        with zipfile.ZipFile(path) as zf:
            workbook_xml = zf.read("xl/workbook.xml").decode("utf-8")
            events_xml = zf.read("xl/worksheets/sheet2.xml").decode("utf-8")
        _check("workbook main tab", SHEET_MAIN in workbook_xml, SHEET_MAIN)
        _check(
            "workbook events tab",
            "Critical Events" in workbook_xml and "Fault Cond." in workbook_xml,
            SHEET_EVENTS,
        )
        _check("workbook event text", EVENT_ENTRY in events_xml and "T0" in events_xml, "T0 row")
        _check("sheet name length", len(SHEET_EVENTS) <= 31, str(len(SHEET_EVENTS)))
        trimmed_fd, trimmed_path = tempfile.mkstemp(suffix=".xlsx")
        os.close(trimmed_fd)
        try:
            book.save_touchdown_copy(trimmed_path)
            with zipfile.ZipFile(trimmed_path) as zf:
                trimmed_xml = zf.read("xl/worksheets/sheet1.xml").decode("utf-8")
            _check(
                "touchdown sheet columns",
                "rel_alt_m" in trimmed_xml
                and "freefall" not in trimmed_xml
                and "entry_speed_mps" not in trimmed_xml
                and "shown_on_console" not in trimmed_xml,
                "A through Q",
            )
        finally:
            try:
                os.remove(trimmed_path)
            except OSError:
                pass
        _check(
            "emailed events",
            mailed_with_workbook(EVENT_ENTRY)
            and mailed_with_workbook(EVENT_TOUCHDOWN)
            and not mailed_with_workbook(EVENT_HEAT)
            and not mailed_with_workbook(EVENT_IAD)
            and not mailed_with_workbook(EVENT_RETRO_OFF)
            and not mailed_with_workbook(EVENT_POST_LANDING),
            "entry and touchdown only",
        )
        retro = Record(0.3, EVENT_RETRO_OFF, True, 0.0)
        post = Record(10.0, EVENT_POST_LANDING, False, 0.0)
        post.subject = POST_LANDING_SUBJECT
        post.lead_events = [retro]
        post.detail = format_telemetry(10.0, held, bmp, hold_tick)
        post_mail = email_body(post)
        _check(
            "post landing email",
            post.subject == POST_LANDING_SUBJECT
            and post_mail.startswith(
                "Timestamp: T0 + 0.300 s\nEvent: Retro Engines Shut Down\n"
                "Timestamp: T0 + 10.000 s\nEvent: 10 seconds Countdown timer completed\n"
            )
            and "Axes" in post_mail
            and "lin acc" in post_mail
            and "bmp280" in post_mail
            and "V=" in post_mail
            and "tgo" not in post_mail
            and "q=" not in post_mail,
            "retro, then countdown, no file",
        )
    finally:
        try:
            os.remove(path)
        except OSError:
            pass

    print("Self-test passed.")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def parse_args():
    parser = argparse.ArgumentParser(
        description="EDL drop-test flight computer for a Raspberry Pi 3B+."
    )
    parser.add_argument("--mpu-address", type=lambda s: int(s, 0), default=MPU_DEFAULT_ADDRESS)
    parser.add_argument("--bmp-address", type=lambda s: int(s, 0), default=BMP_DEFAULT_ADDRESS)
    parser.add_argument("--bus", type=int, default=I2C_BUS_NUMBER)
    parser.add_argument("--sea-level", type=float, default=LOCAL_SEA_LEVEL_HPA)
    parser.add_argument("--bmp-interval", type=float, default=BMP_SAMPLE_INTERVAL_SEC)
    parser.add_argument("--calibrate", type=float, default=2.0)
    parser.add_argument("--duration", type=float, default=0.0,
                        help="Seconds to log after T0. 0 keeps running until Ctrl+C or Ctrl+Z.")
    parser.add_argument("--drop-height-m", type=float, default=DROP_HEIGHT_M)
    parser.add_argument("--outfile", default=WORKBOOK_NAME)
    parser.add_argument("--event-led", type=int, default=LED_EVENT_PIN)
    parser.add_argument("--countdown-led", type=int, default=LED_COUNTDOWN_PIN)
    parser.add_argument("--fault-led", type=int, default=LED_FAULT_PIN)
    parser.add_argument("--no-led", action="store_true")
    parser.add_argument("--no-window", action="store_true")
    parser.add_argument("--no-email", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.self_test:
        run_self_test()
        return

    leds = LedBank(
        args.event_led, args.countdown_led, args.fault_led, enabled=not args.no_led
    )
    display = FlightDisplay(enabled=not args.no_window)
    mailer = Mailer(enabled=not args.no_email)
    workbook = FlightWorkbook(args.outfile)
    stop = {"flag": False}

    def _stop_on_ctrl_z(signum, frame):
        stop["flag"] = True

    if hasattr(signal, "SIGTSTP"):
        try:
            signal.signal(signal.SIGTSTP, _stop_on_ctrl_z)
        except (ValueError, OSError):
            pass
    director = None
    try:
        mpu = open_mpu6050(args.mpu_address, args.bus)
        bmp = open_bmp280(args.bmp_address, args.sea_level)
        director = run_logger(
            mpu, bmp, workbook, display, leds, mailer,
            args.calibrate, args.duration, args.bmp_interval,
            args.drop_height_m,
            stop,
        )
    finally:
        try:
            workbook.save()
            print("Saved flight log to '{}'.".format(os.path.abspath(args.outfile)))
            print("  tab 1: {}".format(SHEET_MAIN))
            print("  tab 2: {}".format(SHEET_EVENTS))
        except Exception as exc:
            print("WARNING: could not write the workbook ({}).".format(exc))
        hold_views(display)
        leds.close()
        mailer.close()
        mail_dir = getattr(director, "touchdown_mail_dir", None) if director is not None else None
        if mail_dir:
            for name in os.listdir(mail_dir):
                try:
                    os.remove(os.path.join(mail_dir, name))
                except OSError:
                    pass
            try:
                os.rmdir(mail_dir)
            except OSError:
                pass


if __name__ == "__main__":
    main()
