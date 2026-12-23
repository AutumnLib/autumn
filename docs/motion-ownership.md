# Autumn motion ownership map

**Baseline:** Autumn `master` @ `8a9ee4e` (2026-12-23).

This document answers “who owns what” and the runtime call chains for **follow**, **moveToPose**, and **driver control**. It is the architecture reference for parity planning.

## Layer diagram

```mermaid
flowchart TB
  subgraph team["Team template / main.cpp"]
    Main["Construct Chassis + optional Resolver in MotionFields"]
    Driver["driver loop: chassis.tank/arcade/curvature"]
    Auton["auton: chassis.move*/follow"]
  end

  subgraph chassis["Chassis (facade)"]
    CSettings["settings(): MotionSettings snapshot"]
    Dispatch["runOrDispatch → motion_handler::move"]
  end

  subgraph mh["motion_handler (global)"]
    MTask["pros::Task single motion slot"]
    Suppress["Resolver::setMotionCorrectionSuppressed"]
  end

  subgraph motion["Motion (owner)"]
    MF["MotionFields"]
    StartStop["start/stop odom + Resolver tasks"]
    Pose["getPose() → resolver pose when running, else odom"]
  end

  subgraph algos["Free-function algorithms (no class)"]
    Follow["follow.cpp"]
    MTP["move_to_pose.cpp"]
    M2P["move_to_point.cpp"]
    Turn["turn_to.cpp"]
    Path["path.cpp spline + RAMSETE"]
    Prof["motion_profiled.cpp"]
  end

  subgraph loc["Localization threads"]
    OdomTask["Odometry::updateLoop"]
    ResTask["Resolver::resolverTask"]
    MCL["MCL inside Resolver loop"]
    EKF["EKF inside Resolver"]
  end

  subgraph drive["IDrivetrain"]
    Tank["TankDrivetrain"]
  end

  Main --> chassis
  Driver --> chassis
  Auton --> chassis
  chassis --> motion
  chassis --> mh
  mh --> algos
  algos --> CSettings
  algos --> Tank
  motion --> OdomTask
  motion --> ResTask
  ResTask --> MCL
  ResTask --> EKF
  ResTask --> OdomTask
  MF --> Tank
  MF --> OdomTask
  MF --> ResTask
  chassis --> Tank
```

## Ownership table

| Concern | Owner | Notes |
|---------|--------|------|
| Team-facing API | `Chassis` | Driver + auton; builds `MotionSettings` per call |
| Thread lifecycle | `Motion` | Starts/stops `Odometry` + optional `Resolver` |
| Async motion mutex | `motion_handler` | One motion task; cancel/notify |
| Pose read during auton | `Motion::getPose()` via `settings.poseGetter` | Resolver-corrected pose when the resolver task is running |
| Wheel odometry integration | `Odometry` | Tank chord / IMU; `pros::Task` |
| Range fusion | `Resolver` | MCL + EKF + gates; `resolverTask` |
| Body-frame commands (driver) | `IDrivetrain` | `Chassis::tank/arcade/curvature` → `setVoltage` on injected drivetrain |
| Body-frame commands (most auton) | Motor groups today | `driveScaled` on `leftMotors` / `rightMotors` in `MotionSettings` (unification is planned) |
| Scalar PID | `IScalarController` / `PidController` | Lateral + angular |
| Path geometry (spline) | `path.cpp` | `plannedPathFromWaypoints`, speed/time plan |
| Path follower (LemLib) | `follow.cpp` | CSV → polyline pursuit |
| Path follower (RW) | `follow.cpp` | `followPlannedRamsete` only; not on `Chassis` |
| Boomerang pose | `move_to_pose.cpp` | Voltage PID + carrot; not profiled |
| Profiled point/turn | `motion_profiled.cpp` | Used when `setProfiledDrive` configured |
| RAMSETE law | `path.cpp` / `control` | `ramsete()`; needs profiled drive + `PlannedPath` |
| Pre-auton relocalize | `Motion::runPreAutonRelocalize` | Wall solve + Resolver |
| Driver mixing | `Chassis::tank/arcade/curvature` | Expo curves → body-frame mV through `IDrivetrain` |

## `MotionFields` injection

Built in `main.cpp` or via `makeDefaultMotionFields`:

- `drivetrain` → `TankDrivetrain` (required for driver and for future auton output)
- `lateral` / `angular` → `PidController`
- `odometry` → owned or external pointer
- `resolver` → optional `Resolver` (MCL+EKF)
- `extraSources` → `IPoseSource` vector
- `settings` → motor pointers, track width, FF/gains (filled by `Chassis::seedMotionSettings` + `setProfiledDrive`)

`Chassis` owns one `Motion`; `Motion` does not reference `Chassis`. `Chassis::settings()` sets `poseGetter` to `[this] { return getPose(); }`, which delegates to `Motion::getPose()`.

## Call chain: `Chassis::follow(asset)`

1. `Chassis::follow` → lambda → `motion_handler::move` (if `async`) or inline.
2. `motion_handler::move` waits for prior task, `onMotionBegin()` → `Resolver::setMotionCorrectionSuppressed(true)`.
3. `autumn::follow(pathAsset, …, settings())` in `follow.cpp`.
4. `parsePathAsset` → `vector<PathPoint>` (`x, y, speed` per line, `endData` terminator) — **LemLib/jerryio-style text asset**.
5. Waypoints converted to `PathWaypoint` with `speedLimit=1`; **`plannedPathFromPolyline`** (straight segments, **not** Catmull–Rom).
6. 10 ms loop: `settings.poseGetter()` → `Motion::getPose()` (resolver-corrected when running).
7. Closest point on **original CSV polyline** (+40 index window); lookahead via `lookaheadPathPoint` on polyline plan.
8. Curvature from `lookaheadCurvature`; speed from CSV **third column** (0–127 scale) → mV; differential mix → `driveScaled(leftMotors, rightMotors, …)`.
9. End: `tankDrive(0,0)`; `onMotionEnd()` re-enables corrections.

**Not used:** `plannedPathFromWaypoints`, `planPathSpeeds`, `followPlannedRamsete`.

## Call chain: `Chassis::moveToPose`

1. `Chassis::moveToPose(Pose, …)` → `autumn::moveToPose` via `motion_handler::move`.
2. **No** `profiledDriveReady` branch (unlike `moveToPoint` / `turnToHeading`).
3. Resolves lateral/angular `ScalarController` (injected or fallback PID from settings).
4. 10 ms loop: boomerang **carrot** `carrotPoint`, line-settle (`isLineSettled`), dual-band exit conditions, slip cap via `horizontalDrift`.
5. Outputs **left/right mV** via `driveScaled` on motor groups — **not** `IDrivetrain::setVoltage` body frame.
6. Optional `chainMinVoltageMv` (mikLib-style) on line-settle flip.

**RW gap:** profiled holonomic-style `moveToPose` / `driveProfiled` to a pose is not implemented; only LemLib-class PID boomerang.

## Call chain: driver control tick (`Chassis::tank` / `arcade` / `curvature`)

1. Called from team `driver` loop (typically 10–20 ms), **not** on the motion task.
2. Reads controller sticks → `ExpoDriveCurve` throttle/steer.
3. `tank`: left/right sticks; `arcade` / `curvature` mix forward and turn.
4. `applyWheelSticks` / `setArcadeSticks` → `motion_.drivetrain().setVoltage(ChassisVoltageCommand{…})` on the injected `TankDrivetrain`.
5. Does **not** use `motion_handler` (operator can drive while auton is idle; auton task uses separate motor commands when running).

## Call chain: profiled `moveToPoint` (contrast)

1. `moveToPoint` checks `profiledDriveReady(settings)` (wheel FF + velocity PIDs from `Chassis::setProfiledDrive`).
2. If true → `moveToPointProfiled` → trapezoid in distance → `driveWheelSpeeds` / velocity loop on tank.
3. If false → voltage PID loop like legacy LemLib.

## Call chain: `followPlannedRamsete` (library-only today)

1. Requires pre-built `PlannedPath` (usually `plannedPathFromWaypoints` + `planPathSpeeds` + `planPathTimes`).
2. Time-parameterized reference pose; `ramsete()` → `speedCmd`, `turnRate`.
3. `driveWheelSpeeds` with wheel velocity PID + FF (`setProfiledDrive`).
4. **No** `Chassis` wrapper; teams must call from custom auton if they build a `PlannedPath` manually.

## Resolver ↔ motion interaction

- During any `motion_handler` motion: MCL corrections **suppressed** (`setMotionCorrectionSuppressed(true)`).
- On motion end: suppression off; optional boundary reanchor if configured.
- Odometry task **always** runs; `Motion::getPose()` returns resolver output while the resolver task is running.

## MCL / odometry (localization side of Motion)

| Component | Thread | Called by |
|-----------|--------|-----------|
| `Odometry::updateLoop` | `pros::Task` | encoders + IMU → `Pose`, `OdomDelta` ring |
| `Resolver::resolverTask` | `pros::Task` | consumes deltas, runs MCL, EKF update, `setPoseIfSeq` |
| `MCL::update` | inside Resolver | distance sensors → measurement |
| Relocalize | sync API | `Motion::runPreAutonRelocalize`, combinatoric wall solve |

## Related

- [localization.md](localization.md)
- [index.md](index.md)