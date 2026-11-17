// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <frc/RobotBase.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/kinematics/SwerveModuleState.h>

void RobotContainer::ConfigureBindings() {
  // Configure your trigger bindings here
}

void RobotContainer::Periodic() {
  DemoPeriodic();
  m_front_left_module->SwerveModulePeriodic();
}

void RobotContainer::SimulationPeriodic() {
  m_front_left_module->SimulationPeriodic();
}

// TEMPORARY: remove when button bindings exist.
void RobotContainer::DemoPeriodic() {
  // Only run in simulation. On a real robot this would spin the wheel on boot.
  if constexpr (!frc::RobotBase::IsSimulation()) {
    return;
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

  m_front_left_module->SetDesiredState({speed, frc::Rotation2d{angle}});
}
