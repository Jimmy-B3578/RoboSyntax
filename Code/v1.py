import numpy as np
import moteus
import asyncio
import math
from ramp import Ramp, LINEAR, ONCEFORWARD

c1 = moteus.Controller(1)
c2 = moteus.Controller(2)
c3 = moteus.Controller(3)

# Ramp objects for smooth interpolation
ramp_x = Ramp(0)
ramp_y = Ramp(0)
ramp_z = Ramp(0)

# Arduino-style interpolation state
_interp_flag_x = 0
_interp_flag_y = 0
_interp_flag_z = 0
_saved_x = None
_saved_y = None
_saved_z = None

def interpolation_x(input_value, duration_ms):
    global _interp_flag_x, _saved_x, ramp_x
    if _saved_x is None or input_value != _saved_x:
        _interp_flag_x = 0
    _saved_x = input_value
    if _interp_flag_x == 0:
        ramp_x.go(input_value, duration_ms, LINEAR, ONCEFORWARD)
        _interp_flag_x = 1
    return ramp_x.update()

def interpolation_y(input_value, duration_ms):
    global _interp_flag_y, _saved_y, ramp_y
    if _saved_y is None or input_value != _saved_y:
        _interp_flag_y = 0
    _saved_y = input_value
    if _interp_flag_y == 0:
        ramp_y.go(input_value, duration_ms, LINEAR, ONCEFORWARD)
        _interp_flag_y = 1
    return ramp_y.update()

def interpolation_z(input_value, duration_ms):
    global _interp_flag_z, _saved_z, ramp_z
    if _saved_z is None or input_value != _saved_z:
        _interp_flag_z = 0
    _saved_z = input_value
    if _interp_flag_z == 0:
        ramp_z.go(input_value, duration_ms, LINEAR, ONCEFORWARD)
        _interp_flag_z = 1
    return ramp_z.update()

async def coordMove(x, y, z, accel):
    fC_X = x + 70
    fC_Y = y
    fC_Z = z + 226.274

    a = 70
    b = 160
    c = 160

    clamp = lambda x: np.clip(x, -1.0, 1.0)
    L = fC_X**2 + fC_Y**2 + fC_Z**2
    r_xz = np.sqrt(fC_X**2 + fC_Z**2)
    r_y = np.sqrt(L - a**2)
    thetaAbductor = np.arctan(fC_X / fC_Z) + np.arccos(clamp(a / r_xz))
    thetaHip = (np.pi / 2) - np.arcsin(clamp(-fC_Y / r_y)) - np.arccos(
        clamp((b**2 - a**2 - c**2 + L) / (2 * b * r_y))
    )
    thetaKnee = np.arccos(clamp((a**2 + b**2 + c**2 - L) / (2 * b * c)))

    thetaAbductor_deg = np.degrees(thetaAbductor)
    thetaHip_deg = np.degrees(thetaHip)
    thetaKnee_deg = np.degrees(thetaKnee)

    motor1 = round((thetaAbductor_deg - 90) / 60, 4)
    motor2 = round((thetaHip_deg - 45) / 60, 4)
    motor3 = round((thetaKnee_deg - 90 + (-motor2*60)) / 60, 4)

    await c1.set_position(
                position=(motor1),
                accel_limit=accel,
                kp_scale=5,
                watchdog_timeout=math.nan,
                query=True,
            )
    await c2.set_position(
                position=(motor2),
                accel_limit=accel,
                kd_scale=1,
                watchdog_timeout=math.nan,
                query=True,
            )
    await c3.set_position(
                position=(-motor3),
                accel_limit=accel,
                kd_scale=1,
                watchdog_timeout=math.nan,
                query=True,
            )

    #print(f"{motor1=}, {motor2=}, {motor3=}")
    #print(f"{thetaAbductor_deg=}, {thetaHip_deg=}, {thetaKnee_deg=}")

async def interpolatedMove(target_x, target_y, target_z, duration_ms, accel):
    """
    Move to target coordinates with smooth interpolation over specified duration.
    
    Args:
        target_x, target_y, target_z: Target coordinates
        duration_ms: Movement duration in milliseconds
        accel: Acceleration limit for motors
    """
    global ramp_x, ramp_y, ramp_z
    
    # Prime the interpolation (will start ramps if targets changed)
    _ = interpolation_x(target_x, duration_ms)
    _ = interpolation_y(target_y, duration_ms)
    _ = interpolation_z(target_z, duration_ms)

    # Move until all ramps are finished
    while ramp_x.isRunning() or ramp_y.isRunning() or ramp_z.isRunning():
        current_x = interpolation_x(target_x, duration_ms)
        current_y = interpolation_y(target_y, duration_ms)
        current_z = interpolation_z(target_z, duration_ms)

        await coordMove(current_x, current_y, current_z, accel)
        await asyncio.sleep(0.01)

async def main():
    await c1.set_stop()
    await c2.set_stop()
    await c3.set_stop()

    await c1.set_position(position=0, accel_limit=1, watchdog_timeout=math.nan)
    await c2.set_position(position=0, accel_limit=1, watchdog_timeout=math.nan)
    await c3.set_position(position=0, accel_limit=1, watchdog_timeout=math.nan)

    await asyncio.sleep(1)

    while True:
        # Move down with smooth interpolation over 2 seconds
        await interpolatedMove(0, 0, -50, 2000, accel=10)
        await asyncio.sleep(1)

        # Move up with smooth interpolation over 1 second
        await interpolatedMove(0, 0, 90, 500, accel=30)
        await asyncio.sleep(0.4)

if __name__ == "__main__":
    asyncio.run(main())
