# Localization (MCL + EKF fusion)

Autumn ships a distance-sensor localization stack under `autumn/localization/`:

- **`FieldMap` / `FieldConfig`**: VEX-style 144×144 in perimeter (±72 in) plus optional rectangular/circular obstacles for raycast prediction.
- **`MCL`**: Monte Carlo localization with field raycast, Gaussian range likelihood, ESS resample, roughening.
- **`EKF`**: 3-state unicycle filter with Joseph-form covariance; MCL pose feeds the measurement update.
- **`Fusion`**: Background task (default 10 ms EKF / 50 ms MCL) that replays `Odometry` deltas, gates corrections (turn rate, NIS, confidence, stability), and writes bounded XY corrections into `Odometry` (heading stays on the IMU).
- **`relocalize`**: `solveDirectWallPose` for start-of-match resets; `plannedBeamReset` when you know which wall was contacted.

## Team wiring

1. Declare four `pros::Distance` sensors in `templates/config.hpp` (ports, body offsets in inches, mounting yaw in radians).
2. Fill `autumn::localization::LocalizationConfig` (defaults mirror tuned values from the MIT reference stack).
3. Construct `autumn::localization::Fusion`, call `configure(config, odom)`, then `start()` after `odom.start()`.
4. Use `fusion.getFusedPose()` for telemetry; motions still read `odom.getPose()` because fusion patches odom in place.
5. Call `autumn::motion_handler::setFusion(&fusion)` once at startup. Async motions then suppress corrections automatically and run boundary reanchor when the motion task finishes. You can still call `setMotionCorrectionSuppressed` manually for blocking moves that do not use `motion_handler::move`.

### Sensor offsets (`SensorConfig`)

| Field | Meaning |
|-------|---------|
| `dx`, `dy` | Sensor position in robot frame (+x right, +y forward), inches |
| `dtheta` | Sensor boresight relative to robot heading, radians clockwise |
| `minRange` / `maxRange` | Valid PROS return window (inches) |
| `minConfidence` | PROS confidence gate (0–63) |

### Tuning

Adjust `MCLConfig`, `EKFConfig`, and `FusionConfig` in one struct:

- **Particles**: `mcl.numParticles` (default 500; lower on memory-limited bots).
- **NIS gate**: `fusion.nisGate` (~9.21 for χ² 3 DOF).
- **Debug trace**: host builds define `AUTUMN_FUSION_TRACE`; call `flushFusionTraceCsv()` for NlGanma-compatible CSV blocks.
- **Corrections**: `fusion.maxCorrectionXY` while moving, `fusion.maxBoundaryCorrectionXY` at motion boundaries.
- **Sensor latency**: `fusion.distanceSampleDelayMs` rewinds odom and shifts MCL raycasts (0 disables; RW often ~40 ms).

## Attribution

MCL/EKF core algorithms are adapted from [NlGanma/vex-v5-localization](https://github.com/NlGanma/vex-v5-localization) (MIT).