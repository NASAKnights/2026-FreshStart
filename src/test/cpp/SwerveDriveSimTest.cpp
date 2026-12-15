#include "gtest/gtest.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/simulation/DriverStationSim.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StructArrayTopic.h>
#include <units/angular_velocity.h>
#include <units/velocity.h>

#include "Constants.hpp"
#include "init/SwerveDrive_Init.hpp"
#include "subsystems/SwerveDrive.hpp"
#include "subsystems/SwerveModule.hpp"

namespace {
constexpr int k_SettleTicks = 150; // 3 seconds of 20 ms loops
constexpr int k_ResetTicks = 50;   // 1 second of 20 ms loops

class SwerveDriveSimTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        frc::sim::DriverStationSim::SetEnabled(true);
        frc::sim::DriverStationSim::NotifyNewData();

        // The motor and encoder objects are shared between tests, so every test builds its own
        // modules and drive over them and starts from a stopped drive.
        fl = GetFrontLeftSwerveModule();
        fr = GetFrontRightSwerveModule();
        bl = GetBackLeftSwerveModule();
        br = GetBackRightSwerveModule();
        drive = new SwerveDrive(*fl, *fr, *bl, *br);

        drive->Drive({0_mps, 0_mps, 0_rad_per_s});
        Step(k_ResetTicks);
    }

    void TearDown() override
    {
        delete drive;
        delete fl;
        delete fr;
        delete bl;
        delete br;
    }

    // Run the periodic and simulation steps for a number of 20 ms loops
    void Step(int ticks)
    {
        for (int i = 0; i < ticks; i++)
        {
            // Phoenix handles control requests in real time, so this loop runs in real time too
            ctre::phoenix::unmanaged::FeedEnable(100);
            drive->Periodic();
            drive->SimulationPeriodic();
            std::this_thread::sleep_for(std::chrono::duration<double>(SwerveModuleConstants::k_SimLoopPeriod.value()));
        }
    }

    frc::ChassisSpeeds Measured() { return drive->GetChassisSpeeds(); }

    SwerveModule *fl = nullptr;
    SwerveModule *fr = nullptr;
    SwerveModule *bl = nullptr;
    SwerveModule *br = nullptr;
    SwerveDrive *drive = nullptr;
};
} // namespace

TEST_F(SwerveDriveSimTest, ForwardConverges)
{
    drive->Drive({1_mps, 0_mps, 0_rad_per_s});
    Step(k_SettleTicks);

    const auto speeds = Measured();
    EXPECT_NEAR(speeds.vx.value(), 1.0, 0.1);
    EXPECT_LT(std::abs(speeds.vy.value()), 0.1);
    EXPECT_LT(std::abs(speeds.omega.value()), 0.1);
}

TEST_F(SwerveDriveSimTest, StrafeConverges)
{
    drive->Drive({0_mps, 1_mps, 0_rad_per_s});
    Step(k_SettleTicks);

    const auto speeds = Measured();
    EXPECT_NEAR(speeds.vy.value(), 1.0, 0.1);
    EXPECT_LT(std::abs(speeds.vx.value()), 0.1);
}

TEST_F(SwerveDriveSimTest, RotateConverges)
{
    drive->Drive({0_mps, 0_mps, 1_rad_per_s});
    Step(k_SettleTicks);

    const auto speeds = Measured();
    EXPECT_NEAR(speeds.omega.value(), 1.0, 0.15);
    EXPECT_LT(std::abs(speeds.vx.value()), 0.1);
    EXPECT_LT(std::abs(speeds.vy.value()), 0.1);
}

TEST_F(SwerveDriveSimTest, AccelerationIsLimited)
{
    drive->Drive({4_mps, 0_mps, 0_rad_per_s});
    Step(10); // 0.2 s

    EXPECT_LT(Measured().vx.value(), DriveConstants::k_maxAcceleration.value() * 0.2 + 0.1);
}

TEST_F(SwerveDriveSimTest, OverMaxTargetStaysUnderWheelCeiling)
{
    drive->Drive({10_mps, 0_mps, 0_rad_per_s});
    Step(300);

    for (const auto &state : drive->GetModuleStates())
    {
        EXPECT_LE(std::abs(state.speed.value()), DriveConstants::k_maxTranslationalVelocity.value() + 0.2);
    }
}

TEST_F(SwerveDriveSimTest, PositionsAdvanceTogether)
{
    drive->Drive({1_mps, 0_mps, 0_rad_per_s});
    Step(k_SettleTicks);

    const auto positions = drive->GetModulePositions();
    double minDistance = positions[0].distance.value();
    double maxDistance = minDistance;
    for (const auto &position : positions)
    {
        EXPECT_NE(position.distance.value(), 0.0);
        minDistance = std::min(minDistance, position.distance.value());
        maxDistance = std::max(maxDistance, position.distance.value());
    }
    EXPECT_LT(maxDistance - minDistance, 0.3);
}

TEST_F(SwerveDriveSimTest, TelemetryIsPublished)
{
    auto subscriber = nt::NetworkTableInstance::GetDefault()
                          .GetStructArrayTopic<frc::SwerveModuleState>("/Swerve/MeasuredStates")
                          .Subscribe({});
    Step(2);

    EXPECT_EQ(subscriber.Get().size(), 4u);
}
