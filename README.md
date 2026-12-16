# Quadcopter Roll Stabilizer with Wind-Gust Compensation

Embedded-style C simulation of a 250 Hz roll-axis PID flight controller with
wind-gust disturbance, hysteretic wind alert, and a latching failsafe.

## Design
- `airframe_step()` – host-only physics (float): wind + motor thrust -> angular
  acceleration -> gyro rate and angle registers.
- `flight_control_loop_step()` – firmware logic: integer-only fixed-point PID
  (gains scaled by 1000), derivative on measurement, clamped integral,
  differential thrust mixing, wind alert (15 deg set / 12 deg clear),
  failsafe cutoff at 45 deg (latched until `flight_clear_failsafe()`).
- `flight_arm_request()` – refuses to arm if failsafe is latched or tilt > 5 deg.

## Sign convention
Positive angle = right side down. Error = target - angle. A positive tilt gives
a negative correction, so right motors speed up and left motors slow down.

## Build & run
```sh
make          # build
make run      # demo telemetry
make test     # regression self-test (sign convention, failsafe latch)
```

## Not yet production-ready
Gyro low-pass filtering / noise handling, sensor fusion for the angle, 4-motor
mixing with pitch/yaw/throttle, watchdog and RC-link-loss failsafe, atomic
status-register access with ISRs, and measured loop timing.
**Simulation only. Do not fly real hardware with this code without extensive
bench testing.**