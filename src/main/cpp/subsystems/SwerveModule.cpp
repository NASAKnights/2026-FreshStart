// Copyright (c) FRC Team 122. All Rights Reserved.

#include "subsystems/SwerveModule.hpp"

#include <cassert>
#include <cmath>
#include <numbers>
#include <string>
#include <utility>

#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <frc/Errors.h>
#include <frc/RobotBase.h>
#include <frc/RobotController.h>
#include <frc/system/plant/DCMotor.h>
#include <frc/system/plant/LinearSystemId.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <units/angular_velocity.h>
#include <units/velocity.h>

using namespace ctre::phoenix6;
using namespace SwerveModuleConstants;

units::turn_t SwerveModule::ComputeZeroedMagnetOffset(units::turn_t currentMagnetOffset,
                                                      units::turn_t currentAbsolutePosition)
{
    const double raw = (currentMagnetOffset - currentAbsolutePosition).value();
    return units::turn_t{raw - std::floor(raw + 0.5)};
}

SwerveModule::SwerveModule(uint8_t module_id,
                           ctre::phoenix6::hardware::TalonFX &drive_motor,
                           ctre::phoenix6::hardware::TalonFX &steer_motor,
                           ctre::phoenix6::hardware::CANcoder &steer_encoder,
                           double drive_gear_ratio,
                           double steer_gear_ratio,
                           double wheel_radius,
                           std::string name) : m_id(module_id),
                                                  m_name(name.empty() ? std::to_string(module_id) : std::move(name)),
                                                  m_driveGearRatio(drive_gear_ratio),
                                                  m_wheelRadius(wheel_radius),
                                                  m_steerGearRatio(steer_gear_ratio),
                                                  m_driveMotor(drive_motor),
                                                  m_steerMotor(steer_motor),
                                                  m_steerEncoder(steer_encoder),
                                                  m_driveSim(frc::LinearSystemId::DCMotorSystem(
                                                                 frc::DCMotor::KrakenX60(),
                                                                 k_SimDriveMomentOfInertia,
                                                                 drive_gear_ratio),
                                                             frc::DCMotor::KrakenX60()),
                                                  m_steerSim(frc::LinearSystemId::DCMotorSystem(
                                                                 frc::DCMotor::KrakenX60(),
                                                                 k_SimSteerMomentOfInertia,
                                                                 steer_gear_ratio),
                                                             frc::DCMotor::KrakenX60())
{
    // Ensure swerve module definitions are valid
    assert(this->m_driveGearRatio != 0 && this->m_steerGearRatio != 0 && this->m_wheelRadius > 0);

    wpi::log::DataLog &log = frc::DataLogManager::GetLog();
    const std::string basePath = std::string(k_LogRootPath) + this->m_name;
    m_driveMotorCurrentLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_DriveCurrentLogName));
    m_driveMotorVoltageLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_DriveVoltageLogName));
    m_steerMotorCurrentLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_SteerCurrentLogName));
    m_steerMotorVoltageLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_SteerVoltageLogName));

    // One time setup of the simulated devices. They do not change while the robot runs.
    if constexpr (frc::RobotBase::IsSimulation())
    {
        // Tell the simulated motors what kind of motor they are
        m_driveMotor.GetSimState().SetMotorType(sim::TalonFXSimState::MotorType::KrakenX60);
        m_steerMotor.GetSimState().SetMotorType(sim::TalonFXSimState::MotorType::KrakenX60);

        // The steer motor and the CANcoder keep the default sim Orientation. Both are fed from
        // the same simulated steer shaft, and the configured motor invert and CANcoder
        // SensorDirection already handle each device's own direction. Giving them different
        // Orientations makes the steer loop push away from its target, so the wheel settles
        // half a turn from where it was told to point.
        //
        // REMINDER: the steer motor's Orientation used to be set to Clockwise_Positive here,
        // because the motor direction had to be reversed before the steer would converge.
        // If the steer starts backtracking (driving away from its target) again, do not flip
        // only the steer motor's Orientation. Change the matching property too, so the motor
        // and the CANcoder still agree: m_steerEncoder.GetSimState().Orientation, or the real
        // device settings SwerveModuleConstants::k_SteerMotorInverted and
        // k_CANcoderSensorDirection. Flipping only one side reintroduces the half-turn error.
    }
}

double SwerveModule::WheelCircumference() const
{
    return 2.0 * std::numbers::pi * m_wheelRadius;
}

/// Public Methods

frc::SwerveModuleState SwerveModule::GetCurrentState()
{
    // The drive motor reports wheel rotations per second
    const double wheel_rps = m_driveMotor.GetVelocity().GetValue().value();
    const frc::Rotation2d angle{units::radian_t{m_steerMotor.GetPosition().GetValue()}};

    return frc::SwerveModuleState{units::meters_per_second_t{wheel_rps * WheelCircumference()}, angle};
}

frc::SwerveModulePosition SwerveModule::GetPosition()
{
    // The drive motor reports wheel rotations
    const double wheel_rotations = m_driveMotor.GetPosition().GetValue().value();
    const frc::Rotation2d angle{units::radian_t{m_steerMotor.GetPosition().GetValue()}};

    return frc::SwerveModulePosition{units::meter_t{wheel_rotations * WheelCircumference()}, angle};
}

void SwerveModule::SetDesiredState(frc::SwerveModuleState desiredState)
{
    const frc::Rotation2d currentAngle{units::radian_t{m_steerMotor.GetPosition().GetValue()}};

    // Flip the wheel direction instead of rotating more than a quarter turn
    desiredState.Optimize(currentAngle);
    this->m_desiredState = desiredState;

    this->_state_changed_flag = true;
}

void SwerveModule::SetEncoderZero()
{
    // Capture the wheel's current position and call it 0
    configs::CANcoderConfiguration config{};
    const auto refreshStatus = m_steerEncoder.GetConfigurator().Refresh(config, k_ConfigTimeout);
    auto absoluteSignal = m_steerEncoder.GetAbsolutePosition().WaitForUpdate(k_ConfigTimeout);

    // Never write an offset computed from a failed read
    if (!refreshStatus.IsOK() || !absoluteSignal.GetStatus().IsOK())
    {
        FRC_ReportWarning("Module {} encoder zero not set: could not read the CANcoder", this->m_name);
        return;
    }

    const units::turn_t absolute = absoluteSignal.GetValue();

    config.MagnetSensor.MagnetOffset = ComputeZeroedMagnetOffset(config.MagnetSensor.MagnetOffset, absolute);
    m_steerEncoder.GetConfigurator().Apply(config, k_ConfigTimeout);
}

void SwerveModule::Reset()
{
    const frc::Rotation2d currentAngle{units::radian_t{m_steerMotor.GetPosition().GetValue()}};

    // Stop the wheel, keep it pointing where it is
    this->m_desiredState = frc::SwerveModuleState{0_mps, currentAngle};
    this->_state_changed_flag = true;
}

void SwerveModule::SwerveModulePeriodic()
{
    // Build the network table path for this module, e.g. "Swerve/FrontLeft"
    const std::string keyPrefix = std::string(k_DashboardPrefix) + this->m_name;

    // Only talk to the motors when a new desired state has been set
    if (this->_state_changed_flag)
    {
        // The drive motor works in wheel rotations per second, so convert the m/s setpoint
        const units::turns_per_second_t wheel_rps{m_desiredState.speed.value() / WheelCircumference()};

        // Command the drive motor to the desired wheel speed
        m_driveMotor.SetControl(controls::VelocityVoltage{0_tps}.WithSlot(k_ClosedLoopSlot).WithVelocity(wheel_rps));

        // Command the steer motor to the desired wheel angle
        m_steerMotor.SetControl(controls::PositionVoltage{0_tr}.WithSlot(k_ClosedLoopSlot).WithPosition(m_desiredState.angle.Radians()));

        // Publish the new setpoint. Only done on a change; NetworkTables keeps the last value
        frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_DesiredAngleKey),
                                       m_desiredState.angle.Degrees().value());
        frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_DesiredVelocityKey),
                                       m_desiredState.speed.value());

        // The new state has been sent, so clear the flag
        this->_state_changed_flag = false;
    }

    // Publish the steer angle as reported by the steer motor (fused with the CANcoder)
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_ReportedAngleKey),
                                   units::degree_t{m_steerMotor.GetPosition().GetValue()}.value());

    // Publish the raw absolute angle from the CANcoder
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_CANcoderAngleKey),
                                   units::degree_t{m_steerEncoder.GetAbsolutePosition().GetValue()}.value());

    // Publish the drive speed (wheel rotations per second)
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_VelocityKey),
                                   m_driveMotor.GetVelocity().GetValue().value());

    // Publish the drive speed in meters per second, to compare with the desired velocity
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_VelocityMpsKey),
                                   this->GetCurrentState().speed.value());

    // Record the drive and steer motor current and voltage in the data log
    m_driveMotorCurrentLog.Append(m_driveMotor.GetSupplyCurrent().GetValue().value());
    m_driveMotorVoltageLog.Append(m_driveMotor.GetMotorVoltage().GetValue().value());
    m_steerMotorCurrentLog.Append(m_steerMotor.GetSupplyCurrent().GetValue().value());
    m_steerMotorVoltageLog.Append(m_steerMotor.GetMotorVoltage().GetValue().value());
}

void SwerveModule::SimulationPeriodic()
{
    auto &driveSimState = m_driveMotor.GetSimState();
    auto &steerSimState = m_steerMotor.GetSimState();
    auto &encoderSimState = m_steerEncoder.GetSimState();

    // The simulated devices need to know the battery voltage
    const units::volt_t batteryVoltage = frc::RobotController::GetBatteryVoltage();
    driveSimState.SetSupplyVoltage(batteryVoltage);
    steerSimState.SetSupplyVoltage(batteryVoltage);
    encoderSimState.SetSupplyVoltage(batteryVoltage);

    // Drive the physics models with the voltage the motor controllers are asking for
    m_driveSim.SetInputVoltage(driveSimState.GetMotorVoltage());
    m_steerSim.SetInputVoltage(steerSimState.GetMotorVoltage());
    m_driveSim.Update(k_SimLoopPeriod);
    m_steerSim.Update(k_SimLoopPeriod);

    // The physics models are on the wheel / steer shaft side. The motors want rotor values,
    // which are the shaft values multiplied by the gear ratio.
    const units::turn_t driveShaftPosition{m_driveSim.GetAngularPosition()};
    const units::turns_per_second_t driveShaftVelocity{m_driveSim.GetAngularVelocity()};
    driveSimState.SetRawRotorPosition(driveShaftPosition * m_driveGearRatio);
    driveSimState.SetRotorVelocity(driveShaftVelocity * m_driveGearRatio);

    const units::turn_t steerShaftPosition{m_steerSim.GetAngularPosition()};
    const units::turns_per_second_t steerShaftVelocity{m_steerSim.GetAngularVelocity()};
    steerSimState.SetRawRotorPosition(steerShaftPosition * m_steerGearRatio);
    steerSimState.SetRotorVelocity(steerShaftVelocity * m_steerGearRatio);
    
    // The CANcoder sits on the steer shaft
    encoderSimState.SetRawPosition(steerShaftPosition);
    encoderSimState.SetVelocity(steerShaftVelocity);
}
