# Localization (MCL + EKF)

Distance sensors on the robot can correct wheel odometry on a VEX field map.

- **FieldMap**: 144×144 in field with optional obstacles for raycasts.
- **MCL**: particle filter using range measurements.
- **EKF**: smooths pose estimates; MCL supplies measurements.
- **Resolver**: background task that applies bounded XY corrections to odometry (heading from the IMU).
- **relocalize**: wall-based pose reset helpers for match start.

## Wiring

1. Create four `pros::Distance` sensors in `src/main.cpp` (ports, offsets in inches, mounting angle in radians).
2. Fill `autumn::localization::LocalizationConfig` (defaults are a reasonable starting point).
3. Build `autumn::localization::Resolver`, call `configure(config, odom)`, then `start()` after `odom.start()`.
4. Read pose with `chassis.getPose()` or `resolver.getResolvedPose()`.

Put the resolver in `MotionFields` and start the chassis through `Chassis::start()` so async motions see corrected pose. You can instead call `autumn::motion_handler::setResolver(&resolver)` at startup.

### Sensor offsets (`SensorConfig`)

| Field | Meaning |
|-------|---------|
| `dx`, `dy` | Sensor on the robot (+x right, +y forward), inches |
| `dtheta` | Boresight vs robot heading, radians clockwise |
| `minRange` / `maxRange` | Valid range window, inches |
| `minConfidence` | PROS confidence gate (0–63) |

### Tuning

Edit `MCLConfig`, `EKFConfig`, and `ResolverConfig` inside `LocalizationConfig`:

- **Particles**: `mcl.numParticles` (default 500).
- **NIS gate**: `resolver.nisGate` (often ~9.21 for three states).
- **Corrections**: `resolver.maxCorrectionXY` while driving; `resolver.maxBoundaryCorrectionXY` at the end of a move.
- **Latency**: `resolver.distanceSampleDelayMs` compensates sensor delay (0 turns compensation off).

## Credit

MCL/EKF logic is adapted from [NlGanma/vex-v5-localization](https://github.com/NlGanma/vex-v5-localization) (MIT).