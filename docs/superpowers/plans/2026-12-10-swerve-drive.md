# SwerveDrive Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build `SwerveDrive`, the `frc2::SubsystemBase` that combines four `SwerveModule`s into chassis-level control and measurement, as specified.

**Architecture:** Pure, testable pieces first (compile-time wheel geometry, acceleration limiter), then the small `SwerveModule::GetPosition()` change, then the `SwerveDrive` class on top, then wiring into `RobotContainer`. The drive owns kinematics only; gyro, pose, vision and joystick control stay out.

**Tech Stack:** C++20, WPILib 2026 command-based, CTRE Phoenix 6, GoogleTest (`src/test/cpp`, run with `./gradlew testDesktopCpp`).

**Spec:** `docs/superpowers/specs/2026-12-10-swerve-drive-design.md`

## Global Constraints

- Module order everywhere (constructor, arrays, constants): **front-left, front-right, back-left, back-right**.
- Robot frame is WPILib's: +x forward, +y left, CCW-positive angles. `Drive()` takes **robot-relative** `frc::ChassisSpeeds`.
- Module translations are **center-relative** and robot-frame; the raw wheel coordinates exist only to derive them.
- Geometry `static_assert` tolerance: 1 mm (`DriveConstants::k_GeometryTolerance`).
- Limits: `k_maxTranslationalVelocity` 4 m/s, `k_maxRotationalVelocity` 6 rad/s (existing); new `k_maxAcceleration` 3.0 m/s², `k_maxAngularAcceleration` 6.0 rad/s² (placeholders, hand-checked against motor capability, comment required).
- Placeholder wheel coordinates (m): FL (0.55, 0.55), FR (0.55, 0), BL (0, 0.55), BR (0, 0).
- Loop period constant 20 ms (`DriveConstants::k_LoopPeriod`); acceleration limit uses it as `dt`.
- Constants follow existing `k_` naming in `Constants.hpp`; no new vendor dependencies.
- Do not add anything to `SwerveDrive` beyond the spec's API (no gyro, pose, field-relative, slow mode).

## Review Focus

Inputs the spec implies but a straight reading would not test (each is pinned by a test in the named task):

1. A target above the physical max (e.g. 10 m/s) must not drive any wheel above 4 m/s. (Task 4)
2. A target set before the robot is disabled must not resume when it is re-enabled. (Task 5)
3. `XLock()` followed by `Drive()` must release the lock. (Task 5)
4. Module arrays must be in FL, FR, BL, BR order; a swapped order must be detectable. (Task 5, via X-lock angles)
5. A rotated, non-square wheel layout must give the same robot-frame translations as the unrotated one, and a swapped or mirrored order must be rejected. (Task 1)

---

### Task 1: Wheel geometry (compile-time)

**Files:**
- Create: `src/main/include/SwerveGeometry.hpp`
- Create: `src/test/cpp/SwerveGeometryTest.cpp`
- Modify: `src/main/include/Constants.hpp` (`DriveConstants`: add coordinates, derived offsets, tolerance, `static_assert`; **keep** the `k_*MountAngle` constants until Task 3)

**Interfaces:**
- Produces (all `constexpr`, header-only, namespace `SwerveGeometry`, plain `double` meters, no WPILib units so tests can call them with bad inputs):
  - `struct Point { double x; double y; };`
  - `using Quad = std::array<Point, 4>;` (index order FL, FR, BL, BR)
  - `constexpr Point Centroid(const Quad&)`
  - `constexpr Quad ToRobotFrame(const Quad&)`: subtract centroid, then rotate so that the vector `mid(FL,FR) − mid(BL,BR)` points along +x.
  - `constexpr bool IsRectangle(const Quad&, double tol)`: FL+BR = FR+BL, |FL−BR| = |FR−BL|, and (FR−FL) ⟂ (BR−FR), each within `tol`.
  - `constexpr bool IsClockwiseOrder(const Quad&)`: `cross(FR−FL, BR−FR) < 0`.
  - `constexpr bool IsValid(const Quad&, double tol)` = both of the above.
- Produces in `DriveConstants`: `k_GeometryTolerance` (`double`, 1e-3), `k_WheelCoordinates` (`SwerveGeometry::Quad`), `k_ModuleOffsets` (`SwerveGeometry::Quad`, = `ToRobotFrame(k_WheelCoordinates)`).

- [ ] **Step 1: Write failing tests** in `SwerveGeometryTest.cpp` (include `SwerveGeometry.hpp`), using the placeholder square `{{0.55,0.55},{0.55,0},{0,0.55},{0,0}}` as `kSquare`:
  - `ToRobotFrame_UnrotatedSquare`: result is FL (+0.275,+0.275), FR (+0.275,−0.275), BL (−0.275,+0.275), BR (−0.275,−0.275), `EXPECT_NEAR` 1e-9.
  - `ToRobotFrame_RotatedAndShifted`: build the same square rotated 30° about the origin and shifted by (3, −2); `ToRobotFrame` gives the same four points as above (1e-9). This is the key rotated-frame test.
  - `ToRobotFrame_NonSquareRectangle`: 0.60 (front-back) × 0.50 (left-right) rectangle, rotated 100°; result is (±0.30, ±0.25) with the right signs.
  - `IsValid_AcceptsRotatedRectangle`: true for the rotated square and rotated 0.6×0.5 rectangle at tol 1e-3.
  - `IsClockwiseOrder_RejectsSwappedAndMirrored`: false when FL and FR are swapped (mirror), and false when FL and BR are swapped.
  - `IsRectangle_RejectsMovedCorner`: false when one corner of the square is moved 5 cm.
  - `ConstantsAreValid`: `EXPECT_TRUE(SwerveGeometry::IsValid(DriveConstants::k_WheelCoordinates, DriveConstants::k_GeometryTolerance))` and `k_ModuleOffsets[0]` is (+0.275,+0.275).
- [ ] **Step 2: Run** `./gradlew testDesktopCpp`. Expected: compile FAIL (`SwerveGeometry.hpp` missing).
- [ ] **Step 3: Implement `SwerveGeometry.hpp`.** Use a small `constexpr` Newton-iteration `Sqrt(double)` instead of `std::sqrt`, so nothing depends on toolchain `constexpr` math (this resolves the spec's open point; no trig needed, rotate by the unit front vector `u`: `x' = u.x·x + u.y·y`, `y' = −u.y·x + u.x·y`).
- [ ] **Step 4: Add the constants** to `DriveConstants` per the Interfaces block (placeholder coordinates from Global Constraints) and `static_assert(SwerveGeometry::IsValid(k_WheelCoordinates, k_GeometryTolerance), "...message naming the order FL, FR, BL, BR and clockwise FL→FR→BR→BL...")`. Include a comment: coordinates may be in any shared frame, replace after measuring.
- [ ] **Step 5: Run** `./gradlew testDesktopCpp`. Expected: all `SwerveGeometryTest` PASS and existing tests still pass.
- [ ] **Step 6: Prove the guard works.** Temporarily swap the FL and FR coordinates in `Constants.hpp`; the build must FAIL on the `static_assert`. Revert the swap.
- [ ] **Step 7: Commit** `feat: compile-time swerve wheel geometry with order checks`.

---

### Task 2: Acceleration limiter

**Files:**
- Create: `src/main/include/subsystems/AccelerationLimiter.hpp`, `src/main/cpp/subsystems/AccelerationLimiter.cpp`
- Create: `src/test/cpp/AccelerationLimiterTest.cpp`
- Modify: `src/main/include/Constants.hpp` (`DriveConstants`: `k_maxAcceleration`, `k_maxAngularAcceleration`, `k_LoopPeriod`)

**Interfaces:**
- Produces: `frc::ChassisSpeeds LimitAcceleration(const frc::ChassisSpeeds& previous, const frc::ChassisSpeeds& target, units::second_t dt, units::meters_per_second_squared_t maxAcceleration, units::radians_per_second_squared_t maxAngularAcceleration);`
- Produces constants: `k_maxAcceleration` (`units::meters_per_second_squared_t{3.0}`), `k_maxAngularAcceleration` (`units::radians_per_second_squared_t{6.0}`), `k_LoopPeriod` (`units::second_t{0.02}`), with the "must not exceed motor capability; conservative for first hardware runs" comment.

- [ ] **Step 1: Write failing tests** (limits 3 m/s², 6 rad/s², dt 0.02):
  - `WithinLimitPassesThrough`: prev (1,0,0), target (1.05,0,0.05) → returned equals target.
  - `LimitsVectorMagnitude`: prev 0, target (4,0,0) → vx = 0.06, vy = 0.
  - `PreservesDirection`: prev 0, target (3,4,0) → magnitude 0.06 and vx/vy = 0.75.
  - `LimitsDiagonalChange`: prev (1,0,0), target (1,1,0) → (1.0, 0.06, 0).
  - `LimitsOmega`: prev 0, target omega 6 → omega 0.12.
  - `BrakingUsesSameLimit`: prev (2,0,0), target 0 → vx = 1.94.
  - `ZeroDtReturnsPrevious`.
- [ ] **Step 2: Run** `./gradlew testDesktopCpp`. Expected: compile FAIL.
- [ ] **Step 3: Implement `LimitAcceleration`** as declared: scale the (Δvx, Δvy) vector down to `maxAcceleration·dt` if longer; clamp Δomega to `±maxAngularAcceleration·dt`.
- [ ] **Step 4: Add the three constants** to `DriveConstants`.
- [ ] **Step 5: Run** `./gradlew testDesktopCpp`. Expected: PASS.
- [ ] **Step 6: Commit** `feat: add chassis acceleration limiter`.

---

### Task 3: `SwerveModule::GetPosition()` and `angle_offset` removal

**Files:**
- Modify: `src/main/include/subsystems/SwerveModule.hpp`, `src/main/cpp/subsystems/SwerveModule.cpp`, `src/main/cpp/init/SwerveDrive_Init.cpp` (four getters), `src/main/include/Constants.hpp` (delete `k_*MountAngle`)
- Test: `src/test/cpp/SwerveModuleSimTest.cpp`

**Interfaces:**
- Produces: `frc::SwerveModulePosition SwerveModule::GetPosition();` returning `{units::meter_t{wheelRotations × WheelCircumference()}, steerAngle}`, where wheel rotations is the drive motor position and the angle is built exactly as in `GetCurrentState()`.
- Changes: the `SwerveModule` constructor loses its `double angle_offset` parameter (and `m_angleOffset`, and its doc comment). All four `Get*SwerveModule()` calls drop the mount-angle argument.

- [ ] **Step 1: Write failing tests** in `SwerveModuleSimTest.cpp`:
  - `PositionDistanceGrowsWhileDriving`: command 2 m/s at 0°, `Step(k_SettleTicks)`, record `d0 = module->GetPosition().distance`, `Step(50)`, assert `d1 − d0` is within 0.3 of 2.0 (one second at 2 m/s) and `d0 > 0`.
  - `PositionAngleMatchesState`: command 45°, settle; `GetPosition().angle` degrees is within 0.5 of `GetCurrentState().angle` degrees.
- [ ] **Step 2: Run** `./gradlew testDesktopCpp`. Expected: compile FAIL (`GetPosition` undeclared).
- [ ] **Step 3: Implement `GetPosition()`** (declaration with doc comment in the header, body in the cpp).
- [ ] **Step 4: Remove `angle_offset`** from the header, constructor, member list, the four factory calls and the four `k_*MountAngle` constants. `grep -rn "angle_offset\|m_angleOffset\|MountAngle" src` must return nothing.
- [ ] **Step 5: Run** `./gradlew testDesktopCpp`. Expected: all module tests PASS.
- [ ] **Step 6: Commit** `feat: add SwerveModule::GetPosition and drop unused angle_offset`.

---

### Task 4: `SwerveDrive` core (Drive, limiting, getters)

**Files:**
- Rewrite: `src/main/include/subsystems/SwerveDrive.hpp` (replace the stale Rebuilt copy entirely), `src/main/cpp/subsystems/SwerveDrive.cpp` (currently empty)
- Create: `src/test/cpp/SwerveDriveSimTest.cpp`

**Interfaces:**
- Consumes: `LimitAcceleration` (Task 2), `DriveConstants::k_ModuleOffsets / k_maxTranslationalVelocity / k_maxRotationalVelocity / k_maxAcceleration / k_maxAngularAcceleration / k_LoopPeriod` (Tasks 1–2), `SwerveModule::GetPosition()` (Task 3).
- Produces (`class SwerveDrive : public frc2::SubsystemBase`):
  - `SwerveDrive(SwerveModule& frontLeft, SwerveModule& frontRight, SwerveModule& backLeft, SwerveModule& backRight);` (non-owning; modules outlive the drive; builds `frc::SwerveDriveKinematics<4>` from `k_ModuleOffsets` converted to `frc::Translation2d`)
  - `void Periodic() override;` `void SimulationPeriodic() override;`
  - `void Drive(frc::ChassisSpeeds robotRelative);` (stores target only)
  - `std::array<frc::SwerveModuleState, 4> GetModuleStates();`
  - `std::array<frc::SwerveModulePosition, 4> GetModulePositions();`
  - `frc::ChassisSpeeds GetChassisSpeeds();` (measured, via kinematics)
  - `const frc::SwerveDriveKinematics<4>& GetKinematics() const;`

- [ ] **Step 1: Write failing tests** in `SwerveDriveSimTest.cpp`. Copy the fixture style of `SwerveModuleSimTest` (enable DS sim, `FeedEnable(100)`, 20 ms real-time sleep). `SetUp` builds the four modules with the existing getters and a `SwerveDrive`; `TearDown` deletes the drive then the modules. `Step(n)` runs `drive->Periodic(); drive->SimulationPeriodic();` per tick. Tests:
  - `ForwardConverges`: `Drive({1_mps,0_mps,0_rad_per_s})`, settle 150 ticks; measured vx within 0.1 of 1.0, |vy| < 0.1, |omega| < 0.1.
  - `StrafeConverges`: `Drive({0,1_mps,0})`; vy ≈ 1.0 (±0.1), |vx| < 0.1.
  - `RotateConverges`: `Drive({0,0,1_rad_per_s})`; omega ≈ 1.0 (±0.15), |vx|,|vy| < 0.1.
  - `AccelerationIsLimited`: start at rest, `Drive({4_mps,0,0})`, `Step(10)` (0.2 s); measured vx < 3.0·0.2 + 0.1.
  - `OverMaxTargetStaysUnderWheelCeiling` (Review Focus 1): `Drive({10_mps,0,0})`, settle 300 ticks; every `GetModuleStates()[i].speed` ≤ 4.0 + 0.2 m/s.
  - `PositionsAdvanceTogether`: after driving forward 150 ticks all four `GetModulePositions()[i].distance > 0`, and the max−min spread is < 0.3 m.
  - `TelemetryIsPublished`: after one `Periodic()`, a subscriber on `/Swerve/MeasuredStates` (`GetStructArrayTopic<frc::SwerveModuleState>`) `.Get()` has size 4.
- [ ] **Step 2: Run** `./gradlew testDesktopCpp`. Expected: compile FAIL.
- [ ] **Step 3: Implement the class.** `Periodic()` for now does: limit (`LimitAcceleration(m_lastCommanded, m_target, k_LoopPeriod, ...)` → `m_lastCommanded`), `ToSwerveModuleStates`, desaturate to `k_maxTranslationalVelocity` using the kinematics' `DesaturateWheelSpeeds(&states, k_maxTranslationalVelocity)`, `SetDesiredState` on each module in FL, FR, BL, BR order, call `SwerveModulePeriodic()` on each, then publish three NT struct publishers under `/Swerve/`: `MeasuredStates`, `DesiredStates` (post-desaturation), `ChassisSpeeds` (measured). `SimulationPeriodic()` calls each module's `SimulationPeriodic()`. Disabled/XLock/Stop/ZeroEncoders come in Task 5, so these tests enable the DS.
- [ ] **Step 4: Run** `./gradlew testDesktopCpp`. Expected: PASS.
- [ ] **Step 5: Commit** `feat: SwerveDrive core with acceleration limiting`.

---

### Task 5: `Stop`, `XLock`, `ZeroEncoders`, disabled handling

**Files:**
- Modify: `src/main/include/subsystems/SwerveDrive.hpp`, `src/main/cpp/subsystems/SwerveDrive.cpp`
- Test: `src/test/cpp/SwerveDriveSimTest.cpp`

**Interfaces:**
- Consumes: Task 4's `SwerveDrive`.
- Produces: `void Stop();` (= `Drive({0,0,0})`), `void XLock();`, `void ZeroEncoders();` (calls `SetEncoderZero()` on all four modules).
- Behavior inside `Periodic()`, evaluated first each loop:
  1. If `frc::DriverStation::IsDisabled()`: target = zero, `m_lastCommanded = GetChassisSpeeds()`, clear XLock.
  2. If XLock is set: each module gets `{0_mps, angle of its k_ModuleOffsets entry}`; `m_lastCommanded = GetChassisSpeeds()`; skip the limiter.
  3. Otherwise the Task 4 path.
- `Drive()` clears XLock.

- [ ] **Step 1: Write failing tests** (same fixture):
  - `StopBrakesToZero`: drive 2 m/s forward, settle, `Stop()`, 150 ticks; |vx| < 0.1.
  - `XLockPointsWheelsInAnX` (Review Focus 4): from straight-ahead wheels, `XLock()`, 150 ticks; measured steer angles in FL, FR, BL, BR order are **45°, −45°, −45°, 45°** (±3°). (The radial angles are 45, −45, 135, −135; the module's optimizer reverses the wheels that would turn more than a quarter turn, hence −45 and 45 for BL and BR.) Wheel speeds ≈ 0.
  - `DriveReleasesXLock` (Review Focus 3): after `XLock()` settles, `Drive({1_mps,0,0})`, 150 ticks; vx ≈ 1.0 (±0.1).
  - `DisabledClearsTarget` (Review Focus 2): `Drive({1_mps,0,0})`, step 100; `DriverStationSim::SetEnabled(false)` + `NotifyNewData()`, `Step(5)`; re-enable, `Step(150)`; |vx| < 0.1 (it must not resume 1 m/s).
  - `ZeroEncodersKeepsWheelsStraight`: `ZeroEncoders()` then 50 ticks of `Stop()`; all four steer angles within 5° of 0.
- [ ] **Step 2: Run** `./gradlew testDesktopCpp`. Expected: compile FAIL.
- [ ] **Step 3: Implement** the three methods, the disabled handling and XLock mode per the Interfaces block.
- [ ] **Step 4: Run** `./gradlew testDesktopCpp`. Expected: PASS.
- [ ] **Step 5: Commit** `feat: SwerveDrive stop, x-lock, encoder zeroing and disabled handling`.

---

### Task 6: Factory and `RobotContainer` wiring

**Files:**
- Modify: `src/main/cpp/init/SwerveDrive_Init.cpp` (`GetSwerveDrive()`), `src/main/include/init/SwerveDrive_Init.hpp` (doc comment), `src/main/include/RobotContainer.h`, `src/main/cpp/RobotContainer.cpp`, `src/main/cpp/RobotContainer_builder.cpp`, `src/main/cpp/Robot.cpp`, `src/main/include/Constants.hpp` (`DemoConstants`)

**Interfaces:**
- Consumes: `SwerveDrive` (Tasks 4–5), the four existing module getters.
- Produces: `SwerveDrive* GetSwerveDrive();` builds the four modules with their getters and returns `new SwerveDrive(*fl, *fr, *bl, *br)` (caller owns the drive; modules live for the program's lifetime, never freed). Replaces the `return NULL` stub.

- [ ] **Step 1: Implement `GetSwerveDrive()`** and update its comment in the header.
- [ ] **Step 2: Rewire `RobotContainer`.** Replace `std::vector<SwerveModule*> m_modules` with `SwerveDrive* m_drive` from `GetSwerveDrive()`. Remove the module-tick loops from `Periodic()` and delete `SimulationPeriodic()` plus its call in `Robot.cpp` (the scheduler runs subsystem `Periodic`/`SimulationPeriodic`). Set the default command to `frc2::cmd::Run([this]{ m_drive->Stop(); }, {m_drive})`. The zero-encoders button calls `m_drive->ZeroEncoders()` (still `IgnoringDisable(true)`).
- [ ] **Step 3: Replace the module demo with a TEMPORARY chassis-speed demo.** It must be a command that **requires the drive** (a plain `Drive()` call from `Periodic()` would be overridden every loop by the default `Stop()` command). Suggested form: a `frc2::Trigger` on `frc::DriverStation::IsTeleopEnabled()` that runs the demo command while true; the command restarts a step timer when it starts. Steps (each `DemoConstants::k_DemoStepPeriod` = 2 s): forward, left, backward, right, rotate; speeds from `DemoConstants` (linear ≤ 1 m/s, rotation ≤ 1 rad/s). Replace `k_DemoSpeeds`/`k_DemoAngles` in `DemoConstants` with the new step data. Mark all of it `TEMPORARY: remove when joystick control exists`.
- [ ] **Step 4: Verify.** `./gradlew build` must succeed for the roboRIO target, and `./gradlew testDesktopCpp` must pass.
- [ ] **Step 5: Commit** `feat: wire SwerveDrive into RobotContainer with temporary demo`.

---

### Task 7: Final verification and clean-up

**Files:** none new; reads the whole tree.

- [ ] **Step 1: Leftover check.** `grep -rn "angle_offset\|m_angleOffset\|MountAngle\|m_modules" src` returns nothing; `SwerveDrive.hpp` contains no Pigeon, PIDController, PathPlanner or pose-estimator includes (nothing outside the spec's API).
- [ ] **Step 2: Full run.** `./gradlew testDesktopCpp` and `./gradlew build` both succeed.
- [ ] **Step 3: Sim smoke test.** Run the robot simulation (`./gradlew simulateNative`), enable teleop in the sim GUI, and confirm the demo steps through forward, left, backward, right and rotate, and that `/Swerve/MeasuredStates`, `/Swerve/DesiredStates` and `/Swerve/ChassisSpeeds` appear and update. Report what you saw.
- [ ] **Step 4: Hand off the hardware checklist** to the user (not run by the agent): wheels off the ground; replace the placeholder wheel coordinates with measured values (the build fails if the order is wrong); confirm the four wheels point forward and spin the right way for the forward step before ground tests; confirm the limits against the real robot before raising the demo speeds.
- [ ] **Step 5: Commit** any clean-up as `chore: swerve drive clean-up` (skip if there is none).
