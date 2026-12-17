// Copyright (c) FRC Team 122. All Rights Reserved.

#pragma once

#include <array>

#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveDriveKinematics.h>
#include <frc/kinematics/SwerveModulePosition.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc2/command/SubsystemBase.h>
#include <networktables/StructArrayTopic.h>
#include <networktables/StructTopic.h>

#include "Constants.hpp"
#include "subsystems/SwerveModule.hpp"

/**
 * @brief The four swerve modules combined into one drivebase.
 *
 * Turns a wanted chassis motion into four module commands, and four module measurements back
 * into chassis-level facts. It does only what exists because there are four modules. It has no
 * gyro, pose estimate, field-relative driving or joystick handling; those belong to classes built
 * on top of this one.
 *
 * Module order everywhere is front-left, front-right, back-left, back-right. Module positions
 * come from DriveConstants::k_ModuleOffsets, which is checked at compile time.
 *
 * The drive does not own the modules. They must outlive it. As a SubsystemBase, the command
 * scheduler runs Periodic() every loop (and SimulationPeriodic() in simulation), and that also
 * runs the modules, so nothing else needs to tick them.
 */
class SwerveDrive : public frc2::SubsystemBase
{
public:
  /**
   * @brief Builds the drive around four already built modules.
   *
   * @param frontLeft The front-left module
   * @param frontRight The front-right module
   * @param backLeft The back-left module
   * @param backRight The back-right module
   */
  SwerveDrive(SwerveModule &frontLeft, SwerveModule &frontRight, SwerveModule &backLeft, SwerveModule &backRight);

  /**
   * @brief Runs once per loop: limits acceleration toward the target, commands the modules,
   *        runs them, and publishes telemetry.
   *
   * While the robot is disabled the target is cleared and the acceleration limit restarts from
   * the measured speeds, so an old target never comes back when the robot is enabled again.
   */
  void Periodic() override;

  /// @brief Steps the physics simulation of every module. Simulation only.
  void SimulationPeriodic() override;

  /**
   * @brief Sets the chassis speeds to drive at.
   *
   * Only stores the target. The next Periodic() moves the real speeds toward it, limited by the
   * maximum acceleration, and desaturated to the maximum wheel speed. The target stays until it
   * is replaced.
   *
   * @param robotRelative Wanted speeds, relative to the robot (+x forward, +y left, +omega CCW)
   */
  void Drive(frc::ChassisSpeeds robotRelative);

  /// @brief Sets a zero target. The robot slows to a stop at the maximum acceleration.
  void Stop();

  /**
   * @brief Points the wheels in an X with zero speed, so the robot is hard to push.
   *
   * Each wheel points along the line from the robot's center through it. Holds until the next
   * Drive() or Stop(), or until the robot is disabled.
   *
   * The default command calls Stop() every loop, which releases the lock. To hold an X, call this
   * every loop from a command that requires the drive, e.g. frc2::cmd::Run([&]{ drive.XLock(); },
   * {&drive}) bound with WhileTrue. A one-shot command holds it for a single loop only.
   */
  void XLock();

  /**
   * @brief Captures every module's current steer angle as its zero point.
   *
   * Line all four wheels up straight ahead first. Calls SetEncoderZero() on each module.
   */
  void ZeroEncoders();

  /// @brief The speed and direction each wheel is actually moving and pointing, in module order.
  std::array<frc::SwerveModuleState, 4> GetModuleStates();

  /// @brief How far each wheel has rolled and which way it points, in module order. For odometry.
  std::array<frc::SwerveModulePosition, 4> GetModulePositions();

  /// @brief The chassis speeds the wheels are actually producing, relative to the robot.
  frc::ChassisSpeeds GetChassisSpeeds();

  /// @brief The kinematics for this drive's wheel layout.
  const frc::SwerveDriveKinematics<4> &GetKinematics() const;

private:
  /**
   * @brief The closest chassis speeds to the target that the drive can actually produce.
   *
   * Caps rotation at k_maxRotationalVelocity and translation at k_maxTranslationalVelocity, then
   * scales the result down so no wheel exceeds k_maxTranslationalVelocity.
   */
  frc::ChassisSpeeds Achievable(const frc::ChassisSpeeds &target) const;

  /// @brief The four modules in order front-left, front-right, back-left, back-right
  std::array<SwerveModule *, 4> m_modules;

  frc::SwerveDriveKinematics<4> m_kinematics;

  /// @brief The speeds wanted by the last Drive() call
  frc::ChassisSpeeds m_target;

  /// @brief The speeds commanded last loop. Starting point for the acceleration limit.
  frc::ChassisSpeeds m_lastCommanded;

  /// @brief True while the wheels are held in an X
  bool m_xLock = false;

  /// @brief The module states sent to the modules last loop (after limiting and desaturation)
  std::array<frc::SwerveModuleState, 4> m_desiredStates;

  nt::StructArrayPublisher<frc::SwerveModuleState> m_measuredStatesPublisher;
  nt::StructArrayPublisher<frc::SwerveModuleState> m_desiredStatesPublisher;
  nt::StructPublisher<frc::ChassisSpeeds> m_chassisSpeedsPublisher;
};
