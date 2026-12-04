/**
 * @brief Factory file for creating the Swerve Drive System. 
 */

#pragma once

#include "subsystems/SwerveDrive.hpp"
#include "subsystems/SwerveModule.hpp"

SwerveDrive* GetSwerveDrive();

/// @brief Builds and configures the front left swerve module. Ownership passes to the caller.
SwerveModule* GetFrontLeftSwerveModule();

/// @brief Builds and configures the front right swerve module. Ownership passes to the caller.
SwerveModule* GetFrontRightSwerveModule();

/// @brief Builds and configures the back left swerve module. Ownership passes to the caller.
SwerveModule* GetBackLeftSwerveModule();

/// @brief Builds and configures the back right swerve module. Ownership passes to the caller.
SwerveModule* GetBackRightSwerveModule();
