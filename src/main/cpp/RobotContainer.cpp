// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

void RobotContainer::ConfigureBindings() {
  // Configure your trigger bindings here
}

void RobotContainer::Periodic() {
  m_front_left_module->SwerveModulePeriodic();
}
