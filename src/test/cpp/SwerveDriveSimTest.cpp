#include "gtest/gtest.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <string_view>
#include <thread>

#include <ctre/phoenix6/unmanaged/Unmanaged.hpp>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StructArrayTopic.h>
#include <frc/geometry/Rotation2d.h>
#include <units/angle.h>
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

namespace {
// Distance between two wheel angles in degrees, treating a and a + 180 as the same direction
// (a module may point either way and reverse its drive instead)
double AngleErrorMod180(const frc::Rotation2d &actual, double expectedDegrees)
{
    double diff = std::fmod((actual - frc::Rotation2d{units::degree_t{expectedDegrees}}).Degrees().value(), 180.0);
    if (diff > 90.0)
    {
        diff -= 180.0;
    }
    if (diff < -90.0)
    {
        diff += 180.0;
    }
    return std::abs(diff);
}
} // namespace

TEST_F(SwerveDriveSimTest, StopBrakesToZero)
{
    drive->Drive({2_mps, 0_mps, 0_rad_per_s});
    Step(k_SettleTicks);
    drive->Stop();
    Step(k_SettleTicks);

    EXPECT_LT(std::abs(Measured().vx.value()), 0.1);
}

TEST_F(SwerveDriveSimTest, XLockPointsWheelsInAnX)
{
    drive->XLock();
    Step(k_SettleTicks);

    // Each wheel points along the line from the robot center through it: FL and BR on one
    // diagonal (45 deg), FR and BL on the other (-45 deg). Order is FL, FR, BL, BR.
    const double expected[4] = {45.0, -45.0, -45.0, 45.0};
    const auto states = drive->GetModuleStates();
    for (size_t i = 0; i < 4; i++)
    {
        EXPECT_LT(AngleErrorMod180(states[i].angle, expected[i]), 3.0) << "module " << i;
        EXPECT_LT(std::abs(states[i].speed.value()), 0.1) << "module " << i;
    }
}

TEST_F(SwerveDriveSimTest, DriveReleasesXLock)
{
    drive->XLock();
    Step(k_SettleTicks);
    drive->Drive({1_mps, 0_mps, 0_rad_per_s});
    Step(k_SettleTicks);

    EXPECT_NEAR(Measured().vx.value(), 1.0, 0.1);
}

TEST_F(SwerveDriveSimTest, DisabledClearsTarget)
{
    drive->Drive({1_mps, 0_mps, 0_rad_per_s});
    Step(100);

    frc::sim::DriverStationSim::SetEnabled(false);
    frc::sim::DriverStationSim::NotifyNewData();
    Step(5);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
    Step(k_SettleTicks);

    // The 1 m/s target must not come back after the robot is enabled again
    EXPECT_LT(std::abs(Measured().vx.value()), 0.1);
}

TEST_F(SwerveDriveSimTest, ZeroEncodersKeepsWheelsStraight)
{
    drive->ZeroEncoders();
    drive->Stop();
    Step(k_ResetTicks);

    for (const auto &state : drive->GetModuleStates())
    {
        EXPECT_LT(AngleErrorMod180(state.angle, 0.0), 5.0);
    }
}

TEST(SwerveDriveFactoryTest, GetSwerveDriveWiresModulesInOrder)
{
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();

    // The factory's modules live for the whole program, like on the robot
    SwerveDrive *factoryDrive = GetSwerveDrive();
    ASSERT_NE(factoryDrive, nullptr);

    // Translation plus rotation gives every module a different speed and angle
    factoryDrive->Drive({1_mps, 0_mps, 1_rad_per_s});
    for (int i = 0; i < k_SettleTicks; i++)
    {
        ctre::phoenix::unmanaged::FeedEnable(100);
        factoryDrive->Periodic();
        factoryDrive->SimulationPeriodic();
        std::this_thread::sleep_for(std::chrono::duration<double>(SwerveModuleConstants::k_SimLoopPeriod.value()));
    }
    EXPECT_NEAR(factoryDrive->GetChassisSpeeds().vx.value(), 1.0, 0.1);
    EXPECT_NEAR(factoryDrive->GetChassisSpeeds().omega.value(), 1.0, 0.15);

    // Each module publishes its own measurements under its own name, so this checks that the
    // module named FrontLeft is the one in the front-left slot, and so on
    const std::string_view names[4] = {DriveConstants::k_FrontLeftModuleName, DriveConstants::k_FrontRightModuleName,
                                       DriveConstants::k_BackLeftModuleName, DriveConstants::k_BackRightModuleName};
    for (size_t i = 0; i < 4; i++)
    {
        const auto &offset = DriveConstants::k_ModuleOffsets[i];
        const double wx = 1.0 - 1.0 * offset.y;
        const double wy = 0.0 + 1.0 * offset.x;
        const std::string prefix = std::string(SwerveModuleConstants::k_DashboardPrefix) + std::string(names[i]);
        const double speed = frc::SmartDashboard::GetNumber(prefix + std::string(SwerveModuleConstants::k_VelocityMpsKey), 999);
        const double angle = frc::SmartDashboard::GetNumber(prefix + std::string(SwerveModuleConstants::k_ReportedAngleKey), 999);

        EXPECT_NEAR(std::abs(speed), std::hypot(wx, wy), 0.1) << names[i];
        EXPECT_LT(AngleErrorMod180(frc::Rotation2d{units::degree_t{angle}}, std::atan2(wy, wx) * 180.0 / 3.14159265358979323846), 3.0)
            << names[i];
    }

    factoryDrive->Stop();
    delete factoryDrive;
}

TEST_F(SwerveDriveSimTest, StopAfterOverMaxTargetBrakesImmediately)
{
    // The limiter must ramp toward what the wheels can actually do. Otherwise it winds up toward
    // 10 m/s and Stop() leaves the robot at full speed until it unwinds.
    drive->Drive({10_mps, 0_mps, 0_rad_per_s});
    Step(300);
    drive->Stop();
    Step(25); // 0.5 s

    const double expectedMax =
        DriveConstants::k_maxTranslationalVelocity.value() - DriveConstants::k_maxAcceleration.value() * 0.5;
    EXPECT_LT(Measured().vx.value(), expectedMax + 0.3);
}

TEST_F(SwerveDriveSimTest, RotationIsCappedAtMaxRotationalVelocity)
{
    drive->Drive({0_mps, 0_mps, 20_rad_per_s});
    Step(k_SettleTicks);

    EXPECT_LT(Measured().omega.value(), DriveConstants::k_maxRotationalVelocity.value() + 0.3);
    EXPECT_GT(Measured().omega.value(), DriveConstants::k_maxRotationalVelocity.value() - 0.5);
}

TEST_F(SwerveDriveSimTest, EachPhysicalModuleGetsItsOwnCommand)
{
    // Translation plus rotation gives every module a different speed and angle. Reading the
    // physical modules (not the drive's getters) catches modules wired in the wrong order.
    // For module offset (x, y): wheel velocity = (vx - omega * y, vy + omega * x).
    drive->Drive({1_mps, 0_mps, 1_rad_per_s});
    Step(k_SettleTicks);

    SwerveModule *modules[4] = {fl, fr, bl, br};
    const char *names[4] = {"FL", "FR", "BL", "BR"};
    for (size_t i = 0; i < 4; i++)
    {
        const auto &offset = DriveConstants::k_ModuleOffsets[i];
        const double wx = 1.0 - 1.0 * offset.y;
        const double wy = 0.0 + 1.0 * offset.x;
        const double expectedSpeed = std::hypot(wx, wy);
        const double expectedAngle = std::atan2(wy, wx) * 180.0 / 3.14159265358979323846;

        const auto state = modules[i]->GetCurrentState();
        EXPECT_NEAR(std::abs(state.speed.value()), expectedSpeed, 0.1) << names[i];
        EXPECT_LT(AngleErrorMod180(state.angle, expectedAngle), 3.0) << names[i];
    }
}
