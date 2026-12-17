# SwerveDrive Design

Status: draft for review. Date: 2026-12-10. Branch: `DEV/brennan/create_swerve_drive`.

## Intent

`SwerveModule` is finished and hardware-tested (all four modules report on their CAN IDs). The robot now
needs the class that turns "move the chassis like this" into four module commands, and turns four module
measurements back into chassis-level facts.

`SwerveDrive` is exactly that and nothing more: **the behavior that only exists when four swerve modules are
combined.** Everything that merely *uses* a drivebase (heading, pose, vision, path following, joystick
mapping) sits above it and is out of scope.

The reference is `Rebuilt_2026`'s `SwerveDrive`, which is a god-class: kinematics, Pigeon, pose estimator,
three PhotonVision cameras, a ROS bridge, PathPlanner setup, PID pose-chasing, POI "weighted driving", a
SmartDashboard-driven acceleration limiter, slow/fast modes, a field-relative toggle, and sim heading
integration. We keep only the module-combining core of it.

## Goals

- Convert a robot-relative `frc::ChassisSpeeds` target into four module states, with acceleration limiting and
  desaturation.
- Report measured module states, module positions and measured chassis speeds, which is everything an odometry
  class needs.
- Hold the wheels in an X (`XLock`), stop, and zero all four encoders at once.
- Derive module geometry from one coordinate per wheel, and verify at compile time that the coordinates are a
  valid, correctly ordered rectangle.
- Behave identically in simulation and on hardware.

## Non-goals

- Gyro/heading, pose estimation, vision, PathPlanner, ROS bridge. A later spec covers these as a separate class
  built on this one.
- Field-relative driving, joystick mapping, deadbands, slow/fast modes. These belong to the command/driver layer.
- Chassis-level simulation (fake heading). The module sims already respond to the drive.
- Construction or configuration of motors and CANcoders. That stays in `init/SwerveDrive_Init.cpp`.
- `EnableDrive`/`DisableDrive`, `ResetDriveEncoders`, `SetFast`/`SetSlow`, and every pose/PID/vision method from
  Rebuilt.

## Anti-goals

- The class growing anything that does not follow from combining four modules.
- Limits or geometry that silently disagree with the hardware (a swapped module pair that builds and drives
  wrong).
- Two sources of truth for the geometry (the old `angle_offset` mount angles next to wheel coordinates).

## Approaches considered

1. **Lean drive (chosen).** A `frc2::SubsystemBase` that owns the kinematics and ticks four injected modules.
   Gyro and pose are a separate class later. Smallest surface, testable with sim modules, commands can require
   it.
2. **Port the Rebuilt class and trim it.** Fastest to "something that drives", but it keeps the god-class shape
   and its dependencies (Pigeon, PhotonVision, PathPlanner) before any of that is designed for this robot.
   Rejected: it contradicts the stated goal.
3. **Free functions or a plain class that `RobotContainer` calls.** Fewest concepts, but commands cannot declare
   a requirement on the drivebase, so two commands could drive it at once. Rejected.

## Design

### Ownership and construction

- `SwerveDrive : frc2::SubsystemBase`.
- The constructor takes four `SwerveModule` references **in this order: front-left, front-right, back-left,
  back-right**. The drive does not own the modules or the hardware; they must outlive it.
- `GetSwerveDrive()` in `init/SwerveDrive_Init.cpp` builds the four modules (the existing
  `GetFrontLeftSwerveModule()` etc.), builds the drive and returns it (caller owns).
- The drive's `Periodic()` and `SimulationPeriodic()` tick the four modules, so `RobotContainer` no longer holds a
  module list or ticks modules.

### Geometry (`Constants.hpp`, `DriveConstants`)

Input is one `Translation2d`-style coordinate per wheel, listed FL, FR, BL, BR, in **any shared frame, including
a rotated one**. The coordinates are relative to each other; the frame itself is arbitrary.

Derivation (all `constexpr`):

1. **Center** = centroid of the four points (equals the diagonal midpoint for a rectangle; a bounding-box midpoint
   would be wrong for a rotated frame).
2. **Front direction** = midpoint(FL, FR) − midpoint(BL, BR).
3. **Rotation** = −atan2(front.y, front.x), which puts "front" along +x. WPILib convention then gives +y = left.
4. **Module translation** = rotate(coordinate − center). Translations are always center-relative and robot-frame;
   the original coordinates exist only to derive these.

Compile-time checks (`static_assert`, with a small tolerance, e.g. 1 mm, because rotated values are not exact):

- **Rectangle:** FL + BR = FR + BL; |FL − BR| = |FR − BL|; (FR − FL) ⟂ (BR − FR).
- **Order:** the sequence FL → FR → BR → BL runs clockwise seen from above, i.e. cross(FR − FL, BR − FR) < 0.
  A mirrored or swapped order cannot be fixed by rotating, so it fails the build.

If the roboRIO toolchain rejects `constexpr` `sqrt`/`atan2` (GCC allows it as an extension; the standard does not
before C++26), the same checks run once in the constructor, which reports an error and refuses to construct. That
is the fallback, not the plan.

The old `angle_offset` constructor parameter on `SwerveModule` and the `k_*MountAngle` constants are removed.

**Placeholder values** (replace after measuring): a 0.55 m square, expressed in an unrotated frame with the origin
at the back-right corner: BR (0, 0), BL (0, 0.55), FR (0.55, 0), FL (0.55, 0.55).

### Limits (`Constants.hpp`, `DriveConstants`)

| Constant | Value | Note |
|---|---|---|
| `k_maxTranslationalVelocity` | 4 m/s | exists |
| `k_maxRotationalVelocity` | 6 rad/s | exists |
| `k_maxAcceleration` | 3.0 m/s² (placeholder) | new |
| `k_maxAngularAcceleration` | 6.0 rad/s² (placeholder) | new |

Accelerations must be less than or equal to what the drive motors can provide. This is enforced by hand-chosen
constants with a comment explaining the bound. There is no computed physics check. Both placeholders are
deliberately conservative for first hardware runs.

### Control flow

- `Drive(frc::ChassisSpeeds target)`: **robot-relative**; stores the target and clears XLock. Does nothing else.
  The target persists until replaced. A default command (in `RobotContainer`) calls `Stop()`.
- `Periodic()`, once per loop:
  1. If the robot is disabled: target = zero; last commanded speeds = measured chassis speeds; clear XLock. (This
     is the re-seed, so enabling never starts from a stale command.)
  2. If XLock is active: set each module to zero speed at the angle of its translation from center (radial, so the
     four wheels form an X), bypassing the limiter.
  3. Otherwise **limit**, toward the *achievable* target: rotation capped at `k_maxRotationalVelocity`,
     translation at `k_maxTranslationalVelocity`, then scaled so no wheel exceeds the wheel ceiling.
     (Amended after the final review: limiting toward an unreachable target wound up and delayed braking
     after `Stop()` by up to 2 s.) The change in the (vx, vy) *vector* from the last commanded speeds is limited in
     magnitude to `maxAcceleration × dt`; omega's change is limited to `maxAngularAcceleration × dt`. The same limit
     applies when accelerating and braking. The limited result becomes the new last commanded speeds.
  4. **Desaturate** the module states to the physical max speeds, then call `SetDesiredState` on each module.
  5. Tick the four modules (`SwerveModulePeriodic()`).
  6. Publish telemetry.
- `SimulationPeriodic()` ticks the four module sims.
- `Stop()` = `Drive({0,0,0})` (the limiter then brakes at `maxAcceleration`).
- `XLock()`: set the XLock flag; the drive holds the X until the next `Drive()`/`Stop()`. Because the
  default command calls `Stop()` every loop, holding an X means calling `XLock()` every loop from a
  command that requires the drive (e.g. bound with `WhileTrue`).
- `ZeroEncoders()`: calls `SetEncoderZero()` on all four modules. The dashboard button calls this.
- Getters: `GetModuleStates()`, `GetModulePositions()`, `GetChassisSpeeds()` (measured, via kinematics),
  `GetKinematics()`. Each module array is in FL, FR, BL, BR order.

### `SwerveModule` changes

- **Add** `GetPosition()`: returns `frc::SwerveModulePosition{distance, steerAngle}`. `distance` is how far the
  wheel has rolled along the floor since boot: wheel rotations × wheel circumference (2π × 0.0508 m). The drive
  motor already reports wheel rotations (`SensorToMechanismRatio` is configured). Odometry integrates the change
  in this value each loop.
- **Remove** the `angle_offset` constructor parameter.
- Everything else (state optimization, `SetEncoderZero`, telemetry) is unchanged.

### Telemetry

The drive publishes struct arrays that AdvantageScope's swerve view understands: measured module states, desired
module states (after limiting and desaturation), and measured chassis speeds. The modules keep their existing
per-module keys.

### Simulation

No chassis-level sim. The drive is identical in sim and on hardware; the module physics sims respond to its
commands. Heading simulation belongs to the later gyro/odometry class.

### `RobotContainer` changes

- Owns (or is handed) the `SwerveDrive` instead of a module list.
- Default command: `Stop()`.
- The zero-encoders dashboard button calls `ZeroEncoders()` (still `IgnoringDisable`).
- The module-level demo loop is replaced by a clearly marked **TEMPORARY** chassis-speed demo cycling forward,
  strafe and rotate, capped at 1 m/s (and a low rotation rate), removed when joystick control is specced.
  The current real-robot guard stays: run only while enabled in teleop; the drive's own disabled handling
  makes this consistent.

## Testing

1. **Pure unit tests (no hardware, no sim):**
   - Geometry: center, rotation and translations for an unrotated frame and for a rotated frame; an order
     check that rejects a swapped pair and a mirrored layout. (The `static_assert`s are compile-time, so the
     helpers they call are `constexpr` functions that are also callable from tests with bad inputs.)
   - Limiter: static helper taking previous speeds, target, dt and limits; checks vector-magnitude limiting,
     omega limiting, direction preservation, and no limiting when within range.
2. **Sim test** (in the style of `SwerveModuleSimTest`): four sim modules driven by `Drive()`; measured chassis
   speeds converge to the command; acceleration never exceeds the limit; `XLock` yields the expected angles;
   `Stop()` brakes to zero; disabled state zeroes the target.
3. Existing module tests are updated for the removed `angle_offset` parameter and the new `GetPosition()`.

## Constraints

- C++ on WPILib 2026 command-based; CTRE Phoenix 6 hardware; builds via Gradle (`build.gradle`).
- No new vendor dependencies. Pigeon/PhotonVision/PathPlanner vendordeps stay unused here.
- The stale header `include/subsystems/SwerveDrive.hpp` (a copy of Rebuilt's) is replaced; `SwerveDrive.cpp`
  (currently empty) is written fresh.

## Facts checked against the existing code

- **Removing `angle_offset` is a pure deletion.** It is stored in `m_angleOffset` and never read. No module
  behavior or inversion depends on it; inversion lives in the init configs and the hardware was tested without it.
- **Existing module getters** (`GetFrontLeftSwerveModule()` etc.) return `new SwerveModule(...)` pointers
  (ownership to the caller), over hardware that lives in `init` statics. The drive takes references to the
  pointed-to modules, which `GetSwerveDrive()` keeps alive for the program's lifetime (never freed, same as
  today's robot-lifetime objects).
- **`SetEncoderZero()` writes only the CANcoder `MagnetOffset`** (steer zero). It does not touch drive position,
  so `GetPosition()` distance is continuous across `ZeroEncoders()`. The drive position is zeroed once, in the
  init getters, at construction.
- The wheel radius (0.0508 m) and gear ratios are real Mk5i R2 values. The 4 m/s cap is a deliberate limit below
  the theoretical free speed (about 5.3 m/s).

## Calls made without explicit confirmation

- The drive does not own the modules; `GetSwerveDrive()` constructs them (their hardware stays in `init`
  statics).
- "Disabled" is read with `frc::DriverStation::IsDisabled()`. Tests use `frc::sim::DriverStationSim`, so the
  constructor takes no injected enable-check.
- Telemetry uses NetworkTables `StructArrayPublisher<frc::SwerveModuleState>` and a `StructPublisher<ChassisSpeeds>`,
  as Rebuilt does, under the `Swerve/` prefix.
- Desaturation uses `k_maxTranslationalVelocity` (4 m/s) as the wheel speed ceiling.
- ~~The last commanded speeds stored by the limiter are the limited pre-desaturation command.~~
  Superseded after the final review: the limiter ramps toward the achievable target instead (see
  Control flow step 3).
- XLock angles are radial (angle of each module's translation from center).
- Telemetry key names are left to the builder, following existing `Swerve/` conventions.
- Status: not committed yet; the doc is a draft until you approve it.

## Left to the builder

- The exact `dt` source: a constant 20 ms (matching `k_SimLoopPeriod`) is acceptable; a measured delta clamped to
  a sane range is better if cheap.
- File and function naming within the conventions already used (`k_` constants, `SwerveDrive_Init`).
- Tolerance value for the geometry checks.
- Whether `ZeroEncoders()` is also exposed through a command factory.
- Sim behavior of the temporary demo: with the drive zeroing its target while disabled, the sim demo needs the
  simulated DS enabled (or a guard adjusted); the builder picks the least surprising option.
