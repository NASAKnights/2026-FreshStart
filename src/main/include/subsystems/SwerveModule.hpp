// Copyright (c) FRC Team 122. All Rights Reserved.

#pragma once

#include <string>

#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <frc/geometry/Rotation2d.h>
#include <frc/kinematics/SwerveModulePosition.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/simulation/DCMotorSim.h>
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
 * attached to the shaft of the wheel (the CANcoder), a motor that provides the wheel power
 * (drive motor), and a motor that changes the direction the wheel is pointing (steer motor).
 *
 * The module does not own its hardware. The motors and the CANcoder are passed in by
 * reference, already configured, by the factory in init/SwerveDrive_Init.cpp.
 *
 * This is a plain class, not a frc2::SubsystemBase, so the command scheduler does not run it.
 * SwerveModulePeriodic() must be called every robot loop, and SimulationPeriodic() every loop
 * while simulating (both are called from RobotContainer).
 */
class SwerveModule
{
public:
  /**
   * @brief Main Constructor
   *
   * Builds the module around hardware that has already been configured. Also creates the
   * data log entries and the simulation models for this module.
   *
   * @param module_id The ID of the Swerve Module. Should be unique among all swerve modules
   * @param drive_motor The motor that spins the wheel. Must outlive this object.
   * @param steer_motor The motor that turns the wheel to point it in a direction. Must outlive
   *                    this object.
   * @param steer_encoder The CANcoder on the steer shaft, used to read the wheel's absolute
   *                      angle. Must outlive this object.
   * @param drive_gear_ratio Drive motor rotations per wheel rotation
   * @param steer_gear_ratio Steer motor rotations per steer shaft rotation
   * @param wheel_radius Radius of the wheel, in meters
   * @param name Optional unique name used in log and dashboard keys (e.g. "FrontLeft").
   *             Must not contain spaces (it becomes part of a network table path).
   *             Defaults to the module ID as a string when empty.
   */
  SwerveModule(uint8_t module_id,
               ctre::phoenix6::hardware::TalonFX &drive_motor,
               ctre::phoenix6::hardware::TalonFX &steer_motor,
               ctre::phoenix6::hardware::CANcoder &steer_encoder,
               double drive_gear_ratio,
               double steer_gear_ratio,
               double wheel_radius,
               std::string name = "");

  /**
   * @brief Computes the CANcoder MagnetOffset that makes the sensor read 0 at its current position.
   *
   * The absolute reading already includes the current offset, so the new offset is
   * (current offset - current reading), wrapped into [-0.5, 0.5) turns.
   *
   * Pure calculation with no hardware access, so it can be unit tested.
   *
   * @param currentMagnetOffset The MagnetOffset currently stored in the CANcoder
   * @param currentAbsolutePosition The absolute position the CANcoder currently reads (this
   *                                already includes the current offset)
   * @return The MagnetOffset that would make the CANcoder read 0 right now
   */
  static units::turn_t ComputeZeroedMagnetOffset(units::turn_t currentMagnetOffset,
                                                 units::turn_t currentAbsolutePosition);

  /**
   * @brief Reads the speed and direction the wheel is actually moving and pointing.
   *
   * @return The measured wheel speed (meters per second) and steer angle
   */
  frc::SwerveModuleState GetCurrentState();

  /**
   * @brief Reads how far the wheel has rolled and which way it points, for odometry.
   *
   * The distance is how far the wheel has rolled along the floor since the drive motor's
   * position was last zeroed (at start-up): wheel rotations times the wheel circumference.
   * Odometry adds up the change in this value each loop.
   *
   * @return The rolled distance (meters) and the steer angle
   */
  frc::SwerveModulePosition GetPosition();

  /**
   * @brief Sets the speed and direction the wheel should have.
   *
   * The state is optimized first: if the wheel would have to turn more than a quarter turn,
   * it points the opposite way and reverses the drive instead. The motors are not commanded
   * here; the command is sent the next time SwerveModulePeriodic() runs.
   *
   * @param desiredState The wanted wheel speed (meters per second) and steer angle
   */
  void SetDesiredState(frc::SwerveModuleState desiredState);

  /**
   * @brief Captures the wheel's current position as the CANcoder's zero point.
   *
   * Line the wheel up straight ahead, then call this. It writes a new MagnetOffset to the
   * CANcoder so it reads 0 at the current position, leaving the other CANcoder settings
   * alone. If the CANcoder cannot be read, nothing is written and a warning is reported.
   */
  void SetEncoderZero();

  /**
   * @brief Stops the wheel while keeping it pointing where it is.
   *
   * Sets a zero speed desired state at the current angle. Like SetDesiredState(), it takes
   * effect on the next SwerveModulePeriodic().
   */
  void Reset();

  /**
   * @brief Runs the module's regular work. Call once every robot loop.
   *
   * If a new desired state has been set, sends it to the drive and steer motors and publishes
   * it. Every loop it also publishes the measured values to the dashboard and records the
   * motor current and voltage in the data log.
   */
  void SwerveModulePeriodic();

  /**
   * @brief Runs one step of the physics simulation. Only meaningful in simulation.
   *
   * Feeds the simulated motors and CANcoder with battery voltage, runs the voltage the motor
   * controllers ask for through a physics model of each mechanism, and writes the resulting
   * positions and velocities back into the simulated devices. Call once every robot loop,
   * from the robot's simulation periodic.
   */
  void SimulationPeriodic();

private:
  /**
   * @brief Wheel circumference in meters, from the wheel radius
   *
   * @return 2 * pi * the wheel radius
   */
  double WheelCircumference() const;

  /// @brief The ID of the module. Should be unique among all modules
  uint8_t m_id;

  /// @brief Unique name used in log and dashboard keys. Defaults to the module ID.
  std::string m_name;

  /// @brief The gear ratio between the drive motor and the wheel (motor rotations per wheel rotation)
  double m_driveGearRatio;

  /// @brief Radius of the wheel, in meters
  double m_wheelRadius;

  /// @brief The gear ratio between the steer motor and the steer shaft (motor rotations per shaft rotation)
  double m_steerGearRatio;

  /// @brief The most recent (already optimized) state that was asked for
  frc::SwerveModuleState m_desiredState;

  /// @brief Motor that spins the wheel. Owned by the factory, not by this class.
  ctre::phoenix6::hardware::TalonFX &m_driveMotor;

  /// @brief Motor that turns the wheel to point it. Owned by the factory, not by this class.
  ctre::phoenix6::hardware::TalonFX &m_steerMotor;

  /// @brief Absolute encoder on the steer shaft. Owned by the factory, not by this class.
  ctre::phoenix6::hardware::CANcoder &m_steerEncoder;

  /// @brief Data log entry for the drive motor's supply current
  wpi::log::DoubleLogEntry m_driveMotorCurrentLog;

  /// @brief Data log entry for the drive motor's voltage
  wpi::log::DoubleLogEntry m_driveMotorVoltageLog;

  /// @brief Data log entry for the steer motor's supply current
  wpi::log::DoubleLogEntry m_steerMotorCurrentLog;

  /// @brief Data log entry for the steer motor's voltage
  wpi::log::DoubleLogEntry m_steerMotorVoltageLog;

  /// @brief Physics model of the drive mechanism, on the wheel side of the gearing (simulation only)
  frc::sim::DCMotorSim m_driveSim;

  /// @brief Physics model of the steer mechanism, on the steer shaft side of the gearing (simulation only)
  frc::sim::DCMotorSim m_steerSim;

  /// @brief True when a new desired state is waiting to be sent to the motors
  bool _state_changed_flag = false;
};
