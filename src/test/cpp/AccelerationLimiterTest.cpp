#include "gtest/gtest.h"

#include <cmath>

#include <frc/kinematics/ChassisSpeeds.h>
#include <units/acceleration.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/time.h>
#include <units/velocity.h>

#include "subsystems/AccelerationLimiter.hpp"

namespace {
constexpr units::second_t k_Dt{0.02};
constexpr units::meters_per_second_squared_t k_MaxAccel{3.0};
constexpr units::radians_per_second_squared_t k_MaxAlpha{6.0};

frc::ChassisSpeeds Speeds(double vx, double vy, double omega)
{
    return frc::ChassisSpeeds{units::meters_per_second_t{vx}, units::meters_per_second_t{vy},
                              units::radians_per_second_t{omega}};
}

frc::ChassisSpeeds Limit(const frc::ChassisSpeeds &previous, const frc::ChassisSpeeds &target)
{
    return LimitAcceleration(previous, target, k_Dt, k_MaxAccel, k_MaxAlpha);
}
} // namespace

TEST(AccelerationLimiterTest, WithinLimitPassesThrough)
{
    const auto result = Limit(Speeds(1.0, 0.0, 0.0), Speeds(1.05, 0.0, 0.05));
    EXPECT_NEAR(result.vx.value(), 1.05, 1e-9);
    EXPECT_NEAR(result.vy.value(), 0.0, 1e-9);
    EXPECT_NEAR(result.omega.value(), 0.05, 1e-9);
}

TEST(AccelerationLimiterTest, LimitsVectorMagnitude)
{
    const auto result = Limit(Speeds(0, 0, 0), Speeds(4.0, 0.0, 0.0));
    EXPECT_NEAR(result.vx.value(), 0.06, 1e-9);
    EXPECT_NEAR(result.vy.value(), 0.0, 1e-9);
}

TEST(AccelerationLimiterTest, PreservesDirection)
{
    const auto result = Limit(Speeds(0, 0, 0), Speeds(3.0, 4.0, 0.0));
    EXPECT_NEAR(std::hypot(result.vx.value(), result.vy.value()), 0.06, 1e-9);
    EXPECT_NEAR(result.vx.value() / result.vy.value(), 0.75, 1e-9);
}

TEST(AccelerationLimiterTest, LimitsDiagonalChange)
{
    const auto result = Limit(Speeds(1.0, 0.0, 0.0), Speeds(1.0, 1.0, 0.0));
    EXPECT_NEAR(result.vx.value(), 1.0, 1e-9);
    EXPECT_NEAR(result.vy.value(), 0.06, 1e-9);
}

TEST(AccelerationLimiterTest, LimitsOmega)
{
    const auto result = Limit(Speeds(0, 0, 0), Speeds(0.0, 0.0, 6.0));
    EXPECT_NEAR(result.omega.value(), 0.12, 1e-9);
}

TEST(AccelerationLimiterTest, BrakingUsesSameLimit)
{
    const auto result = Limit(Speeds(2.0, 0.0, 0.0), Speeds(0, 0, 0));
    EXPECT_NEAR(result.vx.value(), 1.94, 1e-9);
}

TEST(AccelerationLimiterTest, ZeroDtReturnsPrevious)
{
    const auto result = LimitAcceleration(Speeds(1.0, 2.0, 0.5), Speeds(4.0, 4.0, 4.0), 0_s, k_MaxAccel, k_MaxAlpha);
    EXPECT_NEAR(result.vx.value(), 1.0, 1e-9);
    EXPECT_NEAR(result.vy.value(), 2.0, 1e-9);
    EXPECT_NEAR(result.omega.value(), 0.5, 1e-9);
}
