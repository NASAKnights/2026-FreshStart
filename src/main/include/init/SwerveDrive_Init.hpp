/**
 * @brief Factory file for creating the Swerve Drive System. 
 */

#pragma once

#include "subsystems/SwerveDrive.hpp"
#include "subsystems/SwerveModule.hpp"

/// @brief Builds the four swerve modules and the drive around them. Ownership of the drive
/// passes to the caller; the modules live for the rest of the program.
SwerveDrive* GetSwerveDrive();

/// @brief Builds and configures the front left swerve module. Ownership passes to the caller.
SwerveModule* GetFrontLeftSwerveModule();

/// @brief Builds and configures the front right swerve module. Ownership passes to the caller.
SwerveModule* GetFrontRightSwerveModule();

/// @brief Builds and configures the back left swerve module. Ownership passes to the caller.
SwerveModule* GetBackLeftSwerveModule();

/// @brief Builds and configures the back right swerve module. Ownership passes to the caller.
SwerveModule* GetBackRightSwerveModule();
