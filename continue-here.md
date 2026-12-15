# Continue here: SwerveDrive implementation

Paused 2026-12-14 after Task 5, at the user's request. Branch `DEV/brennan/create_swerve_drive`.

## What this is

Native (inline) execution of the plan
[docs/superpowers/plans/2026-12-10-swerve-drive.md](docs/superpowers/plans/2026-12-10-swerve-drive.md),
which implements the spec
[docs/superpowers/specs/2026-12-10-swerve-drive-design.md](docs/superpowers/specs/2026-12-10-swerve-drive-design.md).
Execution follows the `superpowers:executing-plans` skill.

## Where it stands

| Task | State | Commits |
|---|---|---|
| 1. Wheel geometry (compile-time) | done | `93512df` |
| 2. Acceleration limiter | done | `0070b71` |
| 3. `SwerveModule::GetPosition()`, drop `angle_offset` | done | `27b18c6` |
| (fix) Steer sim orientation bug | done | `d15253a` |
| 4. `SwerveDrive` core | done | `58c408d` |
| 5. `Stop`, `XLock`, `ZeroEncoders`, disabled handling | done | `9419a1e` |
| 6. Factory + `RobotContainer` wiring + temporary demo | **next** | |
| 7. Final verification and clean-up | not started | |
| Final whole-branch review (fresh reviewer, most capable model) | not started | |

All 37 tests pass at `9419a1e`. These commits are **local only, not pushed** (the last push was `f9029ea`, the spec and plan).

## How to resume

1. Read the ledger: `.superpowers/sdd/2026-12-10-swerve-drive/progress.md` (git-ignored via `.git/info/exclude`).
   Tasks with a `Task N: complete` line are done; do not redo them.
2. Invoke `superpowers:executing-plans` and continue at Task 6. Get the brief with
   `task-start <plan> 6` from that skill's `scripts/` folder; BASE for Task 6 is `9419a1e`.
3. After Task 7, run the final review as the skill describes (review package, then a fresh
   reviewer with the plan's Review Focus section and the ledger's `Ruling:` lines).

## Environment gotchas (Windows, this machine)

- **Java:** Gradle needs `JAVA_HOME=C:\Users\Public\wpilib\2026\jdk`.
- **Test command:** the plan's `./gradlew testDesktopCpp` does not exist. Use
  `./gradlew runFrcUserProgramTestWindowsx86-64DebugGoogleTestExe --rerun --offline`.
  `--rerun` matters: without it Gradle skips the run when nothing changed.
- **Helper scripts** in the workspace folder: `rt.sh <logname>` runs the suite and writes
  `<logname>.log`; `rt-ok.sh <logname>` passes only if every test passes (use it with `task-done`).
- **One test only:** after a build, run
  `build/install/frcUserProgramTest/windowsx86-64/debug/lib/frcUserProgramTest.exe` with
  `GTEST_FILTER=Suite.*` set. The `build/exe/...` copy prints nothing (missing DLLs).
- **Sim tests run in real time** (about 3 minutes for the full suite) and share static motor
  objects between tests, so a test can start with wheels where the previous one left them.
- **`networktables.json`** at the repo root (git-ignored) holds saved Preferences, including
  steer P=120 and D=1.0, which override `Constants.hpp` in the desktop tests. Left untouched.

## Decisions made so far (the ledger has the full text)

- **Steer sim bug (found and fixed):** the steer motor's sim Orientation was `Clockwise_Positive`
  while the CANcoder's was the default, so the steer loop pushed away from its target and the
  wheel settled half a turn off. This caused the 3 module tests that failed on the baseline.
  Both now use the default. A REMINDER comment in `SwerveModule.cpp` (requested by the user) says:
  if steering backtracks again, change the matching property too, not only the motor's orientation.
  This is sim-only; the real `k_SteerMotorInverted` / `k_CANcoderSensorDirection` still need a
  hardware check.
- **Geometry:** a hand-written `constexpr` square root replaces `std::sqrt`, so the compile-time
  check doesn't depend on the toolchain (MSVC on desktop, GCC on the roboRIO).
- **Task 5 tests** compare wheel angles modulo 180°, because the module may point a wheel either
  way and reverse its drive. Module order is still checked.

## Task 6 reminders (from the plan)

- `GetSwerveDrive()` replaces the `return NULL` stub. It builds the four modules and returns
  `new SwerveDrive(*fl, *fr, *bl, *br)`.
- `RobotContainer`: replace the module list with the drive, delete its `SimulationPeriodic()`
  and the call in `Robot.cpp`, set the default command to `Stop()`, and point the zero-encoders
  button at `ZeroEncoders()`.
- The TEMPORARY demo must be a **command that requires the drive**. If it called `Drive()`
  directly, the default `Stop()` command would override it every loop.
- Verify with `./gradlew build` (roboRIO compile) as well as the test suite.
