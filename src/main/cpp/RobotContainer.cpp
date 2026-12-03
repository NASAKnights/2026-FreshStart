// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <frc/DriverStation.h>
#include <frc/RobotBase.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/kinematics/SwerveModuleState.h>

void RobotContainer::ConfigureBindings() {
  // Dashboard button: point every wheel straight ahead, then press this to set the CANcoder zero.
  // Allowed while disabled, since that is when you would do it.
  m_zeroEncodersCommand = frc2::cmd::RunOnce([this] {
                                for (auto* module : m_modules) {
                                  module->SetEncoderZero();
                                }
                              })
                              .IgnoringDisable(true)
                              .WithName("Zero Encoders");
  frc::SmartDashboard::PutData("Swerve/Zero Encoders", m_zeroEncodersCommand.get());
}

void RobotContainer::Periodic() {
  DemoPeriodic();
  for (auto* module : m_modules) {
    module->SwerveModulePeriodic();
  }
}

void RobotContainer::SimulationPeriodic() {
  for (auto* module : m_modules) {
    module->SimulationPeriodic();
  }
}

// TEMPORARY: remove when button bindings exist.
void RobotContainer::DemoPeriodic() {
  // On a real robot, only run while enabled in teleop. When that stops, stop the wheel and
  // rewind the demo so it starts from the first (slowest) step on the next enable.
  if constexpr (!frc::RobotBase::IsSimulation()) {
    if (!frc::DriverStation::IsTeleopEnabled()) {
      if (m_demoStarted) {
        for (auto* module : m_modules) {
          module->Reset();
        }
        m_demoStarted = false;
        m_demoStep = 0;
      }
      return;
    }
  }

  // First time through: start the timer and apply the first step
  if (!m_demoStarted) {
    m_demoStarted = true;
    m_demoTimer.Restart();
    ApplyDemoStep();
    return;
  }

  // Move to the next step each time the step period passes
  if (m_demoTimer.AdvanceIfElapsed(DemoConstants::k_DemoStepPeriod)) {
    m_demoStep++;
    ApplyDemoStep();
  }
}

void RobotContainer::ApplyDemoStep() {
  // Speed and angle advance together. The lists have different lengths, so every
  // speed ends up paired with every angle before the pattern repeats.
  const auto speed = DemoConstants::k_DemoSpeeds[m_demoStep % DemoConstants::k_DemoSpeeds.size()];
  const auto angle = DemoConstants::k_DemoAngles[m_demoStep % DemoConstants::k_DemoAngles.size()];

  for (auto* module : m_modules) {
    module->SetDesiredState({speed, frc::Rotation2d{angle}});
  }
}
