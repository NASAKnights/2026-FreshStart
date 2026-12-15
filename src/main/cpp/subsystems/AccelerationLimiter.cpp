// Copyright (c) FRC Team 122. All Rights Reserved.

#include "subsystems/AccelerationLimiter.hpp"

#include <algorithm>
#include <cmath>

frc::ChassisSpeeds LimitAcceleration(const frc::ChassisSpeeds& previous,
                                     const frc::ChassisSpeeds& target,
                                     units::second_t dt,
                                     units::meters_per_second_squared_t maxAcceleration,
                                     units::radians_per_second_squared_t maxAngularAcceleration) {
  // Largest change allowed this loop
  const double maxDeltaV = (maxAcceleration * dt).value();
  const double maxDeltaOmega = (maxAngularAcceleration * dt).value();

  // Limit the length of the velocity change, not each axis, so the direction is kept
  double deltaVx = (target.vx - previous.vx).value();
  double deltaVy = (target.vy - previous.vy).value();
  const double deltaV = std::hypot(deltaVx, deltaVy);
  if (deltaV > maxDeltaV) {
    const double scale = maxDeltaV / deltaV;
    deltaVx *= scale;
    deltaVy *= scale;
  }

  const double deltaOmega =
      std::clamp((target.omega - previous.omega).value(), -maxDeltaOmega, maxDeltaOmega);

  return frc::ChassisSpeeds{previous.vx + units::meters_per_second_t{deltaVx},
                            previous.vy + units::meters_per_second_t{deltaVy},
                            previous.omega + units::radians_per_second_t{deltaOmega}};
}
