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
                           double angle_offset,
                           double drive_gear_ratio,
                           double steer_gear_ratio,
                           double wheel_radius,
                           std::string name) : m_id(module_id),
                                                  m_name(name.empty() ? std::to_string(module_id) : std::move(name)),
                                                  m_driveGearRatio(drive_gear_ratio),
                                                  m_wheelRadius(wheel_radius),
                                                  m_steerGearRatio(steer_gear_ratio),
                                                  m_angleOffset(angle_offset),
                                                  m_driveMotor(drive_motor),
                                                  m_steerMotor(steer_motor),
                                                  m_steerEncoder(steer_encoder)
{
    // Ensure swerve module definitions are valid
    assert(this->m_driveGearRatio != 0 && this->m_steerGearRatio != 0 && this->m_wheelRadius > 0);

    wpi::log::DataLog &log = frc::DataLogManager::GetLog();
    const std::string basePath = std::string(k_LogRootPath) + this->m_name;
    m_driveMotorCurrentLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_DriveCurrentLogName));
    m_driveMotorVoltageLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_DriveVoltageLogName));
    m_steerMotorCurrentLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_SteerCurrentLogName));
    m_steerMotorVoltageLog = wpi::log::DoubleLogEntry(log, basePath + std::string(k_SteerVoltageLogName));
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
    // Only talk to the motors when a new desired state has been set
    if (this->_state_changed_flag)
    {
        // The drive motor works in wheel rotations per second, so convert the m/s setpoint
        const units::turns_per_second_t wheel_rps{m_desiredState.speed.value() / WheelCircumference()};

        // Command the drive motor to the desired wheel speed
        m_driveMotor.SetControl(controls::VelocityVoltage{0_tps}.WithSlot(k_ClosedLoopSlot).WithVelocity(wheel_rps));

        // Command the steer motor to the desired wheel angle
        m_steerMotor.SetControl(controls::PositionVoltage{0_tr}.WithSlot(k_ClosedLoopSlot).WithPosition(m_desiredState.angle.Radians()));

        // The new state has been sent, so clear the flag
        this->_state_changed_flag = false;
    }

    // Build the network table path for this module, e.g. "Swerve/FrontLeft"
    const std::string keyPrefix = std::string(k_DashboardPrefix) + this->m_name;

    // Publish the steer angle as reported by the steer motor (fused with the CANcoder)
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_ReportedAngleKey),
                                   units::degree_t{m_steerMotor.GetPosition().GetValue()}.value());

    // Publish the raw absolute angle from the CANcoder
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_CANcoderAngleKey),
                                   units::degree_t{m_steerEncoder.GetAbsolutePosition().GetValue()}.value());

    // Publish the drive speed (wheel rotations per second)
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_VelocityKey),
                                   m_driveMotor.GetVelocity().GetValue().value());

    // Publish how far the drive wheel has turned (wheel rotations)
    frc::SmartDashboard::PutNumber(keyPrefix + std::string(k_RotationsKey),
                                   m_driveMotor.GetPosition().GetValue().value());

    // Record the drive and steer motor current and voltage in the data log
    m_driveMotorCurrentLog.Append(m_driveMotor.GetSupplyCurrent().GetValue().value());
    m_driveMotorVoltageLog.Append(m_driveMotor.GetMotorVoltage().GetValue().value());
    m_steerMotorCurrentLog.Append(m_steerMotor.GetSupplyCurrent().GetValue().value());
    m_steerMotorVoltageLog.Append(m_steerMotor.GetMotorVoltage().GetValue().value());
}
