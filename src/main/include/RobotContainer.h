// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <vector>

#include <frc/Timer.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/Commands.h>
#include <frc2/command/button/CommandXboxController.h>

#include "Constants.hpp"
#include "subsystems/SwerveModule.hpp"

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

  /// Called every robot loop. Runs the parts that the command scheduler does not.
  void Periodic();

  /// Called every robot loop in simulation. Steps the physics simulation.
  void SimulationPeriodic();

 private:
  // Replace with CommandPS4Controller or CommandJoystick if needed

  // The robot's subsystems are defined here...
  // Every swerve module on the robot. All of them get the same commands.
  std::vector<SwerveModule*> m_modules;

  // Dashboard button (shows up in Glass) that captures the current wheel angle as zero
  frc2::CommandPtr m_zeroEncodersCommand{frc2::cmd::None()};

  void ConfigureBindings();

  // TEMPORARY: demo loop that cycles the module through speeds and angles in simulation.
  // Remove when button bindings exist.
  void DemoPeriodic();
  void ApplyDemoStep();
  frc::Timer m_demoTimer;
  size_t m_demoStep = 0;
  bool m_demoStarted = false;
};
