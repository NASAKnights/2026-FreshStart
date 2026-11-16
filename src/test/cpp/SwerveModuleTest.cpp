#include "gtest/gtest.h"

#include <units/angle.h>

#include "subsystems/SwerveModule.hpp"

namespace {
constexpr double k_Tolerance = 1e-9;

double Zeroed(double offsetTurns, double absoluteTurns)
{
    return SwerveModule::ComputeZeroedMagnetOffset(units::turn_t{offsetTurns}, units::turn_t{absoluteTurns}).value();
}
} // namespace

TEST(ComputeZeroedMagnetOffset, FromZeroOffsetSubtractsReading)
{
    EXPECT_NEAR(Zeroed(0.0, 0.25), -0.25, k_Tolerance);
}

TEST(ComputeZeroedMagnetOffset, AccountsForExistingOffset)
{
    // Reading already includes the 0.1 offset, so new offset = old - reading.
    EXPECT_NEAR(Zeroed(0.1, 0.35), -0.25, k_Tolerance);
}

TEST(ComputeZeroedMagnetOffset, WrapsIntoHalfTurnRange)
{
    // 0.4 - (-0.3) = 0.7, which wraps to -0.3
    EXPECT_NEAR(Zeroed(0.4, -0.3), -0.3, k_Tolerance);
}

TEST(ComputeZeroedMagnetOffset, AlreadyZeroedStaysZero)
{
    EXPECT_NEAR(Zeroed(0.0, 0.0), 0.0, k_Tolerance);
}

TEST(ComputeZeroedMagnetOffset, ResultAlwaysInRange)
{
    const double result = Zeroed(-0.5, 0.25);
    EXPECT_GE(result, -0.5);
    EXPECT_LT(result, 0.5);
}
