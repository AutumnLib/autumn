# Localization (MCL + EKF resolver)

Autumn ships a distance-sensor localization stack under `autumn/localization/`:

- **`FieldMap` / `FieldConfig`**: VEX-style 144×144 in perimeter (±72 in) plus optional rectangular/circular obstacles for raycast prediction.
- **`MCL`**: Monte Carlo localization with field raycast, Gaussian range likelihood, ESS resample, roughening.
- **`EKF`**: 3-state unicycle filter with Joseph-form covariance; MCL pose feeds the measurement update.
- **`Resolver`**: Background task (default 10 ms EKF / 50 ms MCL) that replays `Odometry` deltas, gates corrections (turn rate, NIS, confidence, stability), and writes bounded XY corrections into `Odometry` (heading stays on the IMU).
- **`relocalize`**: `solveDirectWallPose` for start-of-match resets; `plannedBeamReset` when you know which wall was contacted.

## Team wiring

1. Declare four `pros::Distance` sensors in `src/main.cpp` (or your config header): ports, body offsets in inches, mounting yaw in radians.
2. Fill `autumn::localization::LocalizationConfig` (defaults mirror tuned values from the MIT reference stack).
3. Construct `autumn::localization::Resolver`, call `configure(config, odom)`, then `start()` after `odom.start()`.
4. Use `resolver.getResolvedPose()` or `chassis.getPose()` for telemetry. Async motions read pose through `MotionSettings::poseGetter`, which `Chassis` wires to `Motion::getPose()` — resolver output while the resolver task is running, raw odometry otherwise. The resolver still patches `Odometry` in place when corrections apply.
5. Prefer constructing `Resolver` inside `MotionFields` and calling `Chassis::start()` / `Motion::start()` so `motion_handler` receives the resolver pointer automatically. You can also call `autumn::motion_handler::setResolver(&resolver)` once at startup. Async motions suppress corrections during the motion task and may boundary-reanchor when the task finishes. You can still call `setMotionCorrectionSuppressed` manually for blocking moves that do not use `motion_handler::move`.

### Sensor offsets (`SensorConfig`)

| Field | Meaning |
|-------|---------|
| `dx`, `dy` | Sensor position in robot frame (+x right, +y forward), inches |
| `dtheta` | Sensor boresight relative to robot heading, radians clockwise |
| `minRange` / `maxRange` | Valid PROS return window (inches) |
| `minConfidence` | PROS confidence gate (0–63) |

### Tuning

Adjust `MCLConfig`, `EKFConfig`, and `ResolverConfig` in one struct:

- **Particles**: `mcl.numParticles` (default 500; lower on memory-limited bots).
- **NIS gate**: `resolver.nisGate` (~9.21 for χ² 3 DOF).
- **Debug trace**: host builds define `AUTUMN_RESOLVER_TRACE`; call `flushResolverTraceCsv()` for NlGanma-compatible CSV blocks.
- **Corrections**: `resolver.maxCorrectionXY` while moving, `resolver.maxBoundaryCorrectionXY` at motion boundaries.
- **Sensor latency**: `resolver.distanceSampleDelayMs` rewinds odom and shifts MCL raycasts (0 disables; RW often ~40 ms).

## Attribution

MCL/EKF core algorithms are adapted from [NlGanma/vex-v5-localization](https://github.com/NlGanma/vex-v5-localization) (MIT).