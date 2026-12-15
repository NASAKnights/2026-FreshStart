#include "gtest/gtest.h"

#include <chrono>
#include <cmath>
#include <thread>

#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>
#include <frc/geometry/Rotation2d.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/simulation/DriverStationSim.h>
#include <units/angle.h>
#include <units/velocity.h>

#include "Constants.hpp"
#include "init/SwerveDrive_Init.hpp"
#include "subsystems/SwerveModule.hpp"

namespace {
constexpr int k_SettleTicks = 150; // 3 seconds of 20 ms loops
constexpr int k_ResetTicks = 50;   // 1 second of 20 ms loops

class SwerveModuleSimTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        frc::sim::DriverStationSim::SetEnabled(true);
        frc::sim::DriverStationSim::NotifyNewData();
        module = GetFrontLeftSwerveModule();

        // The motor and encoder objects are shared between tests, so start every test from the
        // same place: wheel pointing straight ahead and stopped.
        module->SetDesiredState({0_mps, frc::Rotation2d{0_deg}});
        Step(k_ResetTicks);
    }

    void TearDown() override
    {
        delete module;
    }

    // Run the periodic and simulation steps for a number of 20 ms loops
    void Step(int ticks)
    {
        for (int i = 0; i < ticks; i++)
        {
            // Phoenix handles control requests in real time, so this loop runs in real time too
            ctre::phoenix::unmanaged::FeedEnable(100);
            module->SwerveModulePeriodic();
            module->SimulationPeriodic();
            std::this_thread::sleep_for(std::chrono::duration<double>(SwerveModuleConstants::k_SimLoopPeriod.value()));
        }
    }

    double AngleDegrees() { return module->GetCurrentState().angle.Degrees().value(); }
    double SpeedMps() { return module->GetCurrentState().speed.value(); }

    SwerveModule *module = nullptr;
};
} // namespace

TEST_F(SwerveModuleSimTest, SteerConvergesToPositiveAngle)
{
    module->SetDesiredState({0_mps, frc::Rotation2d{45_deg}});
    Step(k_SettleTicks);
    EXPECT_NEAR(AngleDegrees(), 45.0, 3.0);
}

TEST_F(SwerveModuleSimTest, SteerConvergesToNegativeAngle)
{
    module->SetDesiredState({0_mps, frc::Rotation2d{-45_deg}});
    Step(k_SettleTicks);
    EXPECT_NEAR(AngleDegrees(), -45.0, 3.0);
}

TEST_F(SwerveModuleSimTest, DriveReachesCommandedSpeed)
{
    module->SetDesiredState({2_mps, frc::Rotation2d{0_deg}});
    Step(k_SettleTicks);
    EXPECT_GT(SpeedMps(), 0.0);
    EXPECT_NEAR(SpeedMps(), 2.0, 0.1);
}

TEST_F(SwerveModuleSimTest, OpposingAngleFlipsDriveInsteadOfRotating)
{
    module->SetDesiredState({2_mps, frc::Rotation2d{45_deg}});
    Step(k_SettleTicks);

    module->SetDesiredState({2_mps, frc::Rotation2d{-135_deg}});
    Step(k_SettleTicks);

    EXPECT_NEAR(AngleDegrees(), 45.0, 10.0); // stayed put
    EXPECT_LT(SpeedMps(), 0.0);              // reversed the drive instead
}

TEST_F(SwerveModuleSimTest, PositionDistanceTracksMeasuredSpeed)
{
    // The sign is not asserted on its own: the simulated steer can settle half a turn off, which
    // makes the module reverse the drive. Distance must still follow the measured speed.
    module->SetDesiredState({2_mps, frc::Rotation2d{0_deg}});
    Step(k_SettleTicks);

    const double d0 = module->GetPosition().distance.value();
    Step(50); // one second
    const double d1 = module->GetPosition().distance.value();
    const double speed = SpeedMps();

    EXPECT_GT(std::abs(speed), 1.0);
    EXPECT_NEAR(d1 - d0, speed * 1.0, 0.3);
}

TEST_F(SwerveModuleSimTest, PositionAngleMatchesState)
{
    module->SetDesiredState({0_mps, frc::Rotation2d{45_deg}});
    Step(k_SettleTicks);

    EXPECT_NEAR(module->GetPosition().angle.Degrees().value(), AngleDegrees(), 0.5);
}
