// Copyright (c) FRC Team 122. All Rights Reserved.

#pragma once

#include <string>

#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <frc/geometry/Rotation2d.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/simulation/SimDeviceSim.h>
#include <frc/DataLogManager.h>
#include <wpi/DataLog.h>
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>

#include <units/angle.h>

#include "Constants.hpp"

/**
 * @brief Outlines the structure for a single Swerve Module
 *
 * It is one component of a swerve drive. Consists of an absolute encoder
 * attached to the shaft of the wheel, a motor that provides the wheel power (drive motor),
 * and a motor that changes the direction the wheel is pointing (steer motor)
 */
class SwerveModule
{
public:
  /**
   * @brief Main Constructor
   *
   * @param module_id The ID of the Swerve Module. Should be unique among all swerve modules
   * @param name Optional unique name used in log and dashboard keys (e.g. "FrontLeft").
   *             Must not contain spaces (it becomes part of a network table path).
   *             Defaults to the module ID as a string when empty.
   */
  SwerveModule(uint8_t module_id,
               ctre::phoenix6::hardware::TalonFX &drive_motor,
               ctre::phoenix6::hardware::TalonFX &steer_motor,
               ctre::phoenix6::hardware::CANcoder &steer_encoder,
               double angle_offset,
               double drive_gear_ratio,
               double steer_gear_ratio,
               double wheel_radius,
               std::string name = "");

  /**
   * @brief Computes the CANcoder MagnetOffset that makes the sensor read 0 at its current position.
   *
   * The absolute reading already includes the current offset, so the new offset is
   * (current offset - current reading), wrapped into [-0.5, 0.5) turns.
   */
  static units::turn_t ComputeZeroedMagnetOffset(units::turn_t currentMagnetOffset,
                                                 units::turn_t currentAbsolutePosition);

  frc::SwerveModuleState GetCurrentState();
  void SetDesiredState(frc::SwerveModuleState desiredState);
  void SetEncoderZero();
  void Reset();
  void SwerveModulePeriodic();

private:
  /// @brief Wheel circumference in meters, from the wheel radius
  double WheelCircumference() const;

  /// @brief The ID of the module. Should be unique among all modules
  uint8_t m_id;

  /// @brief Unique name used in log and dashboard keys. Defaults to the module ID.
  std::string m_name;

  /// @brief The gear ratio between the drive motor and the wheel.
  double m_driveGearRatio;
  double m_wheelRadius;
  double m_steerGearRatio;

  double m_angleOffset;

  frc::SwerveModuleState m_desiredState;

  ctre::phoenix6::hardware::TalonFX &m_driveMotor;
  ctre::phoenix6::hardware::TalonFX &m_steerMotor;
  ctre::phoenix6::hardware::CANcoder &m_steerEncoder;

  wpi::log::DoubleLogEntry m_driveMotorCurrentLog;
  wpi::log::DoubleLogEntry m_driveMotorVoltageLog;
  wpi::log::DoubleLogEntry m_steerMotorCurrentLog;
  wpi::log::DoubleLogEntry m_steerMotorVoltageLog;

  bool _state_changed_flag = false;
};
