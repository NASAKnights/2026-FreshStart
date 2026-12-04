// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

// Object Factories
#include "init/SwerveDrive_Init.hpp"

RobotContainer::RobotContainer() {
  // Initialize all of your commands and subsystems here
  // Add each module here as it is built. Everything else loops over this list.
  m_modules.push_back(GetFrontLeftSwerveModule());
  m_modules.push_back(GetFrontRightSwerveModule());
  m_modules.push_back(GetBackLeftSwerveModule());
  m_modules.push_back(GetBackRightSwerveModule());

  // Configure the button bindings
  ConfigureBindings();
}
