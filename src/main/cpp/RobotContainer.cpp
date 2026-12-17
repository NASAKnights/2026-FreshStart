// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <frc/DriverStation.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc2/command/button/Trigger.h>

void RobotContainer::ConfigureBindings() {
  // With no other command running, the drive is told to stop (it slows down at the
  // maximum acceleration).
  m_drive->SetDefaultCommand(frc2::cmd::Run([this] { m_drive->Stop(); }, {m_drive}).WithName("Stop"));

  // Dashboard button: point every wheel straight ahead, then press this to set the CANcoder zero.
  // Allowed while disabled, since that is when you would do it.
  m_zeroEncodersCommand = frc2::cmd::RunOnce([this] { m_drive->ZeroEncoders(); })
                              .IgnoringDisable(true)
                              .WithName("Zero Encoders");
  frc::SmartDashboard::PutData("Swerve/Zero Encoders", m_zeroEncodersCommand.get());

  // TEMPORARY: run the demo while teleop is enabled. Remove when joystick control exists.
  frc2::Trigger([] { return frc::DriverStation::IsTeleopEnabled(); }).WhileTrue(MakeDemoCommand());
}

// TEMPORARY: remove when joystick control exists.
frc2::CommandPtr RobotContainer::MakeDemoCommand() {
  // A command that requires the drive, so the default Stop command does not override it.
  // Each step lasts k_DemoStepPeriod, and the demo starts over from the first step every time
  // it starts.
  return frc2::cmd::Run(
             [this] {
               if (m_demoTimer.AdvanceIfElapsed(DemoConstants::k_DemoStepPeriod)) {
                 m_demoStep++;
               }
               m_drive->Drive(DemoConstants::k_DemoSteps[m_demoStep % DemoConstants::k_DemoSteps.size()]);
             },
             {m_drive})
      .BeforeStarting([this] {
        m_demoStep = 0;
        m_demoTimer.Restart();
      })
      .WithName("TEMPORARY Demo");
}
