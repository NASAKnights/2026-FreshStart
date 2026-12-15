// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

/**
 * The Constants header provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants.  This should not be used for any other
 * purpose.
 *
 * It is generally a good idea to place constants into subsystem- or
 * command-specific namespaces within this header, which can then be used where
 * they are needed.
 */
#include <array>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <ctre/phoenix6/sim/ChassisReference.hpp>
#include <ctre/phoenix6/signals/SpnEnums.hpp>
#include <units/acceleration.h>
#include <units/angle.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/length.h>
#include <units/moment_of_inertia.h>
#include <units/time.h>
#include <units/velocity.h>

#include "SwerveGeometry.hpp"

namespace DriveConstants {
    inline constexpr units::meters_per_second_t k_maxTranslationalVelocity{4};
    inline constexpr units::radians_per_second_t k_maxRotationalVelocity{6};

    // Largest change of chassis speed per second. These must not exceed what the drive motors can
    // actually deliver (checked by hand). PLACEHOLDERS, deliberately conservative for the first
    // hardware runs. Raise them only after measuring the real robot.
    inline constexpr units::meters_per_second_squared_t k_maxAcceleration{3.0};
    inline constexpr units::radians_per_second_squared_t k_maxAngularAcceleration{6.0};

    // Robot loop period, used as dt when limiting acceleration.
    inline constexpr units::second_t k_LoopPeriod{0.02};

    // Swerve module IDs. Must be unique among all modules.
    inline constexpr uint8_t k_FrontLeftModuleID = 1;
    inline constexpr uint8_t k_FrontRightModuleID = 2;
    inline constexpr uint8_t k_BackLeftModuleID = 3;
    inline constexpr uint8_t k_BackRightModuleID = 4;

    // Unique names used in each module's log and dashboard keys.
    inline constexpr std::string_view k_FrontLeftModuleName = "FrontLeft";
    inline constexpr std::string_view k_FrontRightModuleName = "FrontRight";
    inline constexpr std::string_view k_BackLeftModuleName = "BackLeft";
    inline constexpr std::string_view k_BackRightModuleName = "BackRight";

    // Wheel coordinates in meters, in the order front-left, front-right, back-left, back-right.
    // Any shared frame works, even a rotated one, as long as the layout is a rectangle and the
    // order is right (checked at compile time below). PLACEHOLDER: a 0.55 m square. Replace with
    // measured values.
    inline constexpr SwerveGeometry::Quad k_WheelCoordinates{
        {{0.55, 0.55}, {0.55, 0.0}, {0.0, 0.55}, {0.0, 0.0}}};

    // Tolerance for the geometry checks, in meters.
    inline constexpr double k_GeometryTolerance = 1e-3;

    static_assert(SwerveGeometry::IsValid(k_WheelCoordinates, k_GeometryTolerance),
                  "k_WheelCoordinates must be a rectangle listed front-left, front-right, back-left, "
                  "back-right, so that front-left -> front-right -> back-right -> back-left runs clockwise.");

    // Each wheel's position relative to the robot's center, in the robot frame
    // (+x forward, +y left). Derived from k_WheelCoordinates.
    inline constexpr SwerveGeometry::Quad k_ModuleOffsets = SwerveGeometry::ToRobotFrame(k_WheelCoordinates);

    // Orientation of each module relative to the robot's +x (forward) axis.
    inline constexpr units::degree_t k_FrontLeftMountAngle{-45.0};
    inline constexpr units::degree_t k_FrontRightMountAngle{45.0};
    inline constexpr units::degree_t k_BackLeftMountAngle{-135.0};
    inline constexpr units::degree_t k_BackRightMountAngle{135.0};
} // namespace DriveConstants

namespace PhysicalConstants {
    inline constexpr units::meter_t k_swerveDriveWheelRadius{0.0508};
} // namespace PhysicalConstants

namespace CANIDValues {
    // Correspond to color Red
    const int k_FrontLeftDriveMotorID = 10;
    const int k_FrontLeftTurnMotorID = 11;
    const int k_FrontLeftEncoderID = 12;

    // Correspond to color Blue
    const int k_FrontRightDriveMotorID = 20;
    const int k_FrontRightTurnMotorID = 21;
    const int k_FrontRightEncoderID = 22;

    // Correspond to color Green
    const int k_BackLeftDriveMotorID = 30;
    const int k_BackLeftTurnMotorID = 31;
    const int k_BackLeftEncoderID = 32;

    // Correspond to color Yellow
    const int k_BackRightDriveMotorID = 40;
    const int k_BackRightTurnMotorID = 41;
    const int k_BackRightEncoderID = 42;
} // namespace CANIDValues

namespace SwerveModuleConstants {
    // SDS Mk5i R2 gearing. Reduction is wheel rot / motor rot.
    inline constexpr double k_DriveReduction = (14.0 / 54.0) * (32.0 / 25.0) * (15.0 / 30.0);
    inline constexpr double k_SteerReduction = 1.0 / 26.0;

    // Gear ratio is motor rot / wheel rot.
    inline constexpr double k_DriveGearRatio = 1.0 / k_DriveReduction;
    inline constexpr double k_SteerGearRatio = 1.0 / k_SteerReduction;

    inline constexpr ctre::phoenix6::signals::InvertedValue k_DriveMotorInverted =
        ctre::phoenix6::signals::InvertedValue::Clockwise_Positive;
    inline constexpr ctre::phoenix6::signals::InvertedValue k_SteerMotorInverted =
        ctre::phoenix6::signals::InvertedValue::CounterClockwise_Positive;

    inline constexpr ctre::phoenix6::signals::NeutralModeValue k_DriveNeutralMode =
        ctre::phoenix6::signals::NeutralModeValue::Brake;
    inline constexpr ctre::phoenix6::signals::NeutralModeValue k_SteerNeutralMode =
        ctre::phoenix6::signals::NeutralModeValue::Brake;

    // The CANcoder wraps at +/- this many turns.
    inline constexpr units::turn_t k_CANcoderDiscontinuityPoint{0.5};
    inline constexpr ctre::phoenix6::signals::SensorDirectionValue k_CANcoderSensorDirection =
        ctre::phoenix6::signals::SensorDirectionValue::CounterClockwise_Positive;

    // Steer position comes from the CANcoder directly (1 CANcoder rot = 1 wheel steer rot)
    inline constexpr double k_SteerSensorToMechanismRatio = 1.0;

    // Closed loop gain slot used for both motors
    inline constexpr int k_ClosedLoopSlot = 0;

    inline constexpr units::ampere_t k_DriveSupplyCurrentLimit{80.0};
    inline constexpr units::ampere_t k_DriveSupplyCurrentLowerLimit{35.0};
    inline constexpr units::second_t k_DriveSupplyCurrentLowerTime{0.1};

    inline constexpr units::ampere_t k_SteerSupplyCurrentLimit{30.0};
    inline constexpr units::ampere_t k_SteerSupplyCurrentLowerLimit{25.0};
    inline constexpr units::second_t k_SteerSupplyCurrentLowerTime{0.1};

    // Timeout used for every device config Apply/Refresh, SetPosition and signal wait.
    inline constexpr units::second_t k_ConfigTimeout{0.1};

    // Telemetry names. Network table paths must not contain spaces. The unit is part of the name.
    inline constexpr std::string_view k_LogRootPath = "/Swerve/Module/";
    inline constexpr std::string_view k_DriveCurrentLogName = "/DriveMotorCurrent";
    inline constexpr std::string_view k_DriveVoltageLogName = "/DriveMotorVoltage";
    inline constexpr std::string_view k_SteerCurrentLogName = "/SteerMotorCurrent";
    inline constexpr std::string_view k_SteerVoltageLogName = "/SteerMotorVoltage";

    inline constexpr std::string_view k_DashboardPrefix = "Swerve/";
    inline constexpr std::string_view k_ReportedAngleKey = "/ReportedAngle_deg";
    inline constexpr std::string_view k_CANcoderAngleKey = "/CANcoderAngle_deg";
    inline constexpr std::string_view k_VelocityKey = "/Velocity_rps";
    inline constexpr std::string_view k_VelocityMpsKey = "/Velocity_mps";
    inline constexpr std::string_view k_DesiredAngleKey = "/DesiredAngle_deg";
    inline constexpr std::string_view k_DesiredVelocityKey = "/DesiredVelocity_mps";

    // Simulation
    inline constexpr units::kilogram_square_meter_t k_SimDriveMomentOfInertia{0.025};
    inline constexpr units::kilogram_square_meter_t k_SimSteerMomentOfInertia{0.004};
    inline constexpr units::second_t k_SimLoopPeriod{0.02};
    inline constexpr ctre::phoenix6::sim::ChassisReference k_SimSteerOrientation =
        ctre::phoenix6::sim::ChassisReference::Clockwise_Positive;
} // namespace SwerveModuleConstants

// TEMPORARY: values for the simulation demo loop. Remove when button bindings exist.
namespace DemoConstants {
    // Evenly spaced steps, capped at 1.0 m/s for the first hardware runs.
    // All positive so a direction change is obvious
    inline constexpr std::array<units::meters_per_second_t, 5> k_DemoSpeeds{
        0.2_mps, 0.4_mps, 0.6_mps, 0.8_mps, 1.0_mps};

    // 45 -> -135 is a 180 degree jump, to check the wheel reverses instead of rotating
    inline constexpr std::array<units::degree_t, 6> k_DemoAngles{
        0_deg, 90_deg, 180_deg, -90_deg, 45_deg, -135_deg};

    inline constexpr units::second_t k_DemoStepPeriod{2.0};
} // namespace DemoConstants

namespace MotorConstants {
    namespace SwerveModule {
        namespace DriveMotor {
            // Describe the initial values of the PID loop
            // Ported from RumbleBot, where they were tuned per MOTOR rotation. The drive motor now
            // reports WHEEL rotations (motor rot = wheel rot * gear ratio), so the per-rotation
            // gains are scaled by the gear ratio. Still need real tuning on the Mk5i.
            // If tuning, change the Preferences in Glass and then restart the Rio to apply
            const double k_P = 0.2 * SwerveModuleConstants::k_DriveGearRatio;
            const double k_I = 0.5;
            const double k_D = 0.0;
            const double k_S = 0.02496863326;                                  
            const double k_V = 0.1089791826 * SwerveModuleConstants::k_DriveGearRatio;
            const double k_A = 0.0;     

            // The names of the preferences that will store drive motor PID
            inline constexpr std::string_view k_PPrefKey {"SwerveDriveConst_P"};
            inline constexpr std::string_view k_IPrefKey {"SwerveDriveConst_I"};
            inline constexpr std::string_view k_DPrefKey {"SwerveDriveConst_D"};
            inline constexpr std::string_view k_SPrefKey {"SwerveDriveConst_S"};
            inline constexpr std::string_view k_VPrefKey {"SwerveDriveConst_V"};
            inline constexpr std::string_view k_APrefKey {"SwerveDriveConst_A"};
        } // namespace DriveMotor

        namespace SteerMotor {
            // Describe the initial values of the PID loop
            // If tuning, change the Preferences in Glass and then restart the Rio. 
            const double k_P = 100.0;
            const double k_I = 0.0;
            const double k_D = 0.5; 
            const double k_S = 0.1;
            const double k_V = 0.0;
            const double k_A = 0.0;

            // The names of the preferences that will store steer motor PID
            inline constexpr std::string_view k_PPrefKey {"SwerveSteerConst_P"};
            inline constexpr std::string_view k_IPrefKey {"SwerveSteerConst_I"};
            inline constexpr std::string_view k_DPrefKey {"SwerveSteerConst_D"};
            inline constexpr std::string_view k_SPrefKey {"SwerveSteerConst_S"};
            inline constexpr std::string_view k_VPrefKey {"SwerveSteerConst_V"};
            inline constexpr std::string_view k_APrefKey {"SwerveSteerConst_A"};
        } // namespace SteerMotor
    } // namespace SwerveModule
} // namespace MotorConstants
