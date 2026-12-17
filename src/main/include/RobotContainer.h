// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cstddef>

#include <frc/Timer.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/Commands.h>

#include "Constants.hpp"
#include "subsystems/SwerveDrive.hpp"

/**
 * This class is where the bulk of the robot should be declared.  Since
 * Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link Robot} periodic methods (other than the
 * scheduler calls).  Instead, the structure of the robot (including subsystems,
 * commands, and trigger mappings) should be declared here.
 */
class RobotContainer {
 public:
  RobotContainer();

 private:
  // The robot's subsystems are defined here...
  // The drivebase. The command scheduler runs it (and its modules) every loop.
  SwerveDrive* m_drive;

  // Dashboard button (shows up in Glass) that captures the current wheel angles as zero
  frc2::CommandPtr m_zeroEncodersCommand{frc2::cmd::None()};

  void ConfigureBindings();

  // TEMPORARY: demo that drives the chassis through a few slow motions while teleop is
  // enabled. Remove when joystick control exists.
  frc2::CommandPtr MakeDemoCommand();
  frc::Timer m_demoTimer;
  size_t m_demoStep = 0;
};
