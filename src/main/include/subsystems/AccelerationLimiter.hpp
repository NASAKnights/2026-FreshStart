// Copyright (c) FRC Team 122. All Rights Reserved.

#pragma once

#include <frc/kinematics/ChassisSpeeds.h>
#include <units/acceleration.h>
#include <units/angular_acceleration.h>
#include <units/time.h>

/**
 * @brief Moves chassis speeds toward a target without exceeding an acceleration limit.
 *
 * The change in the (vx, vy) velocity vector is limited in length to maxAcceleration * dt, so the
 * robot keeps its direction while it speeds up or slows down. The change in omega is limited to
 * maxAngularAcceleration * dt. The same limits apply when speeding up and when braking.
 *
 * @param previous The speeds that were commanded last loop
 * @param target The speeds that are wanted
 * @param dt Time since the previous speeds were commanded
 * @param maxAcceleration Largest allowed change of the velocity vector per second
 * @param maxAngularAcceleration Largest allowed change of omega per second
 * @return The speeds to command this loop
 */
frc::ChassisSpeeds LimitAcceleration(const frc::ChassisSpeeds& previous,
                                     const frc::ChassisSpeeds& target,
                                     units::second_t dt,
                                     units::meters_per_second_squared_t maxAcceleration,
                                     units::radians_per_second_squared_t maxAngularAcceleration);
