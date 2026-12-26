# Velocity, voltage, profiling, and open drivetrain problems

**Autumn pin:** `master` @ `468ed1a870003d867bfa0538bbecc18028927844`.  
**Related:** [motion-ownership.md](motion-ownership.md).

This document records the owner's direction and what the code does today. It does **not** decide injection or rename APIs.

---

## Owner direction (target product shape)

- **Voltage is the lower level:** motors ultimately receive voltage (millivolts on V5). `IDrivetrain::setVoltage` is the direct “wheels from sticks or PID output” path.
- **Teams should default to velocity in auton:** body-frame or wheel speeds with feedforward + velocity PID, i.e. `IDrivetrain::setVelocity`, for profiled and RW-style motions.
- **Teams can still use voltage:** LemLib-style PID-on-voltage point moves, default path following, and driver control remain valid.
- **Motion profiles can be toggled:** owner intent is that profiling (velocity loop + trapezoid/jerk planning) is a mode teams can turn on and apply where appropriate, not a separate fork of the library.

---

## What is true on `468ed1a`

### Two command levels on `IDrivetrain`

From `include/autumn/chassis/idrivetrain.hpp`:

- `setVoltage(const ChassisVoltageCommand&)` — `forwardMv`, `strafeMv`, `turnMv`
- `setVelocity(const ChassisVelocityCommand&)` — `vxIps`, `vyIps`, `omegaRadps`, optional accel fields

`TankDrivetrain` implements both. Driver code on `Chassis` (`tank`, `arcade`, `curvature`) always calls **`setVoltage`**.

### One-time setup: `Chassis::setProfiledDrive`

`setProfiledDrive(Feedforward feedforward, PID leftVelocityPid, PID rightVelocityPid)` (see `chassis.hpp`):

- Programs `TankDrivetrain::setVelocityGains` on the embedded tank drivetrain.
- Sets `profiledDriveWired_`; `Chassis::settings()` then fills `MotionSettings` with feedforward, velocity PID pointers, and `profiledVelocityDriveReady` when the tank reports `velocityLoopConfigured()`.

There is **no** separate per-motion “profile on/off” flag on `Chassis` motion methods.

### Global profile readiness, not per-call toggle

`profiledDriveReady(const MotionSettings&)` (`motion_profiled.cpp`) is true only when drivetrain, feedforward, both velocity PIDs, and `profiledVelocityDriveReady` are set.

After **`setProfiledDrive` once in `initialize`**, these motions **automatically** take the **velocity / profiled** path when invoked through `Chassis`:

| Motion | Profiled when ready? | Mechanism |
|--------|-------------------|-----------|
| `moveToPoint` | **Yes** | `move_to_point.cpp` branches to `moveToPointProfiled` |
| `turnToHeading` (not swings) | **Yes** | `turn_to.cpp` branches to `turnProfiled` |
| `followPath` (planned pursuit / RAMSETE) | **Required** | `requireProfiledDrive`; fails loud if not ready |
| `moveToPoseProfiled` | **Required** | Separate façade method; always profiled |

These stay **voltage** even when profiled drive is wired:

| Motion | Why |
|--------|-----|
| `moveToPose` (boomerang) | Documented: boomerang unchanged; profiled pose is `moveToPoseProfiled` only |
| `follow` (default LemLib pursuit) | Voltage pursuit in `follow.cpp` |
| `swingToHeading` / `swingToPoint` | Voltage; swings use held-side motor pointer |
| Driver `tank` / `arcade` / `curvature` | Always `setVoltage` |

**Partial wiring trap:** If `MotionSettings` gets a feedforward pointer without a ready velocity loop, `moveToPoint` / `turnToHeading` call `requireProfiledDrive` and **error out** instead of falling back to voltage (`move_to_point.cpp`, `turn_to.cpp`).

**Owner vision vs today:** Profiling is **not** a single startup toggle that upgrades **every** motion (e.g. `moveToPose`, `follow`). It is **global readiness** plus **per-motion implementation**—some auto-switch, some always voltage, some profile-only APIs. There is **no** `Chassis::moveToPoint(..., bool useProfile)` on this pin.

### Voltage as fallback

Without `setProfiledDrive`, point/turn/follow use voltage PID paths. With `setProfiledDrive`, point/turn **prefer** velocity. There is no team-facing “force voltage” switch on those façade methods once profiled is ready.

---

## Open drivetrain problems (record only; owner decides later)

Status: **not implemented** for injection closure. Hard constraints 5–6: **PTO** and **field-centric driver** deferred.

### Hard constraints 1–4 (plain language)

1. **No mecanum / X-drive `IDrivetrain` classes as the injection answer.** Recorded reason: swap goal is **not** satisfied by **subclasses alone**; holonomic types may be **examples later**, not **this design milestone**; parity plan: **do not treat** them as the **swap design**. Constraint 1 prevents shipping holonomic classes while driver/auton/wiring/limits/verification remain open.
2. **No IK on `Chassis`** — wheel mixing stays on `IDrivetrain`.
3. **Motions emit body-frame commands** — no `if (tank)` in motion math; tank may ignore `vy` at drivetrain only.
4. **One auton drivetrain sink** — no new `MotorGroup*` call sites in motions (swing hold is a remaining seam on this pin).

### Undecided: construction and lifetime

Who owns `IDrivetrain` (default `Chassis` ctor vs `MotionFields` vs team-held); how `MotionSettings` seeds without stale `leftMotors`/`rightMotors`; mid-season swap vs full rebuild. `Chassis(MotionFields)` is still a documented trap until honest odometry and geometry.

### Undecided: velocity loop and measurements

Single velocity loop on the object `setVelocity` uses; RPM→in/s at drivetrain; where N-wheel PIDs live for holonomic without leaking motors into motions. Today tank gains go through `setProfiledDrive` → `TankDrivetrain`.

### Undecided: command mode split

Voltage (driver, LemLib PID auton) vs velocity (profiled / RAMSETE). Whether every `IDrivetrain` must implement both or unsupported mode fails loud; brake/stop semantics on non-tank. **Tied to this doc's § Owner direction** — product default velocity in auton vs voltage always available — **wiring not closed.**

### Undecided: geometry-specific limits

Track/wheel on config; RAMSETE unicycle assumptions; holonomic feasible sets and reporting limits back to planners without geometry branches in motions.

### Undecided: swap verification

Council gate: host test runs `moveToPoint` and `follow` through `Chassis` into fake `IDrivetrain` without motor pointers. Unit fakes exist; integration gate does not on `468ed1a`.

### Owner idea: full variable set, tank subset (not adopted)

Holonomic command superset; tank leans down (extra fields inert); `ChassisVelocityCommand` / `ChassisVoltageCommand` already carry strafe fields; `TankDrivetrain` ignores strafe/`vy`. Owner concern: cumbersome `IDrivetrain` and poor fit for future drivetrains with different variables. **No code adoption** under constraint 1 schedule.

### What “done” would mean (future)

Team constructs `Chassis` / `MotionFields` with chosen drivetrain; driver and auton command **only** that instance; body-frame commands share one sink; swap host test passes. Until then: **tank is the supported product default.**

---

## References (headers / sources)

- `include/autumn/chassis/chassis.hpp`, `idrivetrain.hpp`, `drivetrain_commands.hpp`
- `include/autumn/chassis/tank_drivetrain.hpp`
- `src/autumn/motion/move_to_point.cpp`, `turn_to.cpp`, `move_to_pose.cpp`, `follow.cpp`, `motion_profiled.cpp`
- [motion-ownership.md](motion-ownership.md)