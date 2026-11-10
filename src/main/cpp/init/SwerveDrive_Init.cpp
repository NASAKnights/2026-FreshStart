/**
 * Implements the builder of the swerve drive object
 */

#include "Constants.hpp"
#include "init/SwerveDrive_Init.hpp"
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/CANcoder.hpp>
#include <frc/Preferences.h>

// Swerve Drive CAN Bus
static ctre::phoenix6::CANBus NKCANBus{"NKCANivore"};

// Front Left Motor Objects
static ctre::phoenix6::hardware::TalonFX FL_Drive_Motor{CANIDValues::k_FrontLeftDriveMotorID, NKCANBus};
static ctre::phoenix6::hardware::TalonFX FL_Steer_Motor{CANIDValues::k_FrontLeftTurnMotorID, NKCANBus};
static ctre::phoenix6::hardware::CANcoder FL_Encoder{CANIDValues::k_FrontLeftEncoderID, NKCANBus};

// Front Right Motor Objects
static ctre::phoenix6::hardware::TalonFX FR_Drive_Motor{CANIDValues::k_FrontRightDriveMotorID, NKCANBus};
static ctre::phoenix6::hardware::TalonFX FR_Steer_Motor{CANIDValues::k_FrontRightTurnMotorID, NKCANBus};
static ctre::phoenix6::hardware::CANcoder FR_Encoder{CANIDValues::k_FrontRightEncoderID, NKCANBus};

// Back Left Motor Objects
static ctre::phoenix6::hardware::TalonFX BL_Drive_Motor{CANIDValues::k_BackLeftDriveMotorID, NKCANBus};
static ctre::phoenix6::hardware::TalonFX BL_Steer_Motor{CANIDValues::k_BackLeftTurnMotorID, NKCANBus};
static ctre::phoenix6::hardware::CANcoder BL_Encoder{CANIDValues::k_BackLeftEncoderID, NKCANBus};

// Back Right Motor Objects
static ctre::phoenix6::hardware::TalonFX BR_Drive_Motor{CANIDValues::k_BackRightDriveMotorID, NKCANBus};
static ctre::phoenix6::hardware::TalonFX BR_Steer_Motor{CANIDValues::k_BackRightTurnMotorID, NKCANBus};
static ctre::phoenix6::hardware::CANcoder BR_Encoder{CANIDValues::k_BackRightEncoderID, NKCANBus};

// Create Config Object Functions
static ctre::phoenix6::configs::Slot0Configs getDriveMotorSlot0Configs();
static ctre::phoenix6::configs::Slot0Configs getSteerMotorSlot0Configs();
static ctre::phoenix6::configs::CANcoderConfiguration getCANCoderConfig();

// Create Swerve Module Functions
static SwerveModule* GetFrontLeftSwerveModule();
static SwerveModule* GetFrontRightSwerveModule();
static SwerveModule* GetBackLeftSwerveModule();
static SwerveModule* GetBackRightSwerveModule();

SwerveDrive *GetSwerveDrive()
{
    
    
    // Construct the Drive Motor object
    ctre::phoenix6::configs::TalonFXConfiguration driveConfig{};
    ctre::phoenix6::configs::TalonFXConfiguration steerConfig{};

    // Get the motor Slot 0 configs
    driveConfig.Slot0 = getDriveMotorSlot0Configs();
    steerConfig.Slot0 = getSteerMotorSlot0Configs();

    // Construct CANCoder Object


    return NULL;
}

ctre::phoenix6::configs::Slot0Configs getDriveMotorSlot0Configs()
{
    ctre::phoenix6::configs::Slot0Configs slot_config{};

    // Init the preference if it does not already exist.
    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::DriveMotor::k_PPrefKey,
        MotorConstants::SwerveModule::DriveMotor::k_P);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::DriveMotor::k_IPrefKey,
        MotorConstants::SwerveModule::DriveMotor::k_I);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::DriveMotor::k_DPrefKey,
        MotorConstants::SwerveModule::DriveMotor::k_D);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::DriveMotor::k_SPrefKey,
        MotorConstants::SwerveModule::DriveMotor::k_S);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::DriveMotor::k_VPrefKey,
        MotorConstants::SwerveModule::DriveMotor::k_V);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::DriveMotor::k_APrefKey,
        MotorConstants::SwerveModule::DriveMotor::k_A);

    // Save the preference to the config
    slot_config.kP = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::DriveMotor::k_PPrefKey);

    slot_config.kI = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::DriveMotor::k_IPrefKey);

    slot_config.kD = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::DriveMotor::k_DPrefKey);

    slot_config.kS = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::DriveMotor::k_SPrefKey);

    slot_config.kV = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::DriveMotor::k_VPrefKey);

    slot_config.kA = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::DriveMotor::k_APrefKey);

    return slot_config;
}

ctre::phoenix6::configs::Slot0Configs getSteerMotorSlot0Configs()
{
    ctre::phoenix6::configs::Slot0Configs slot_config{};

    // Init the preference if it does not already exist.
    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::SteerMotor::k_PPrefKey,
        MotorConstants::SwerveModule::SteerMotor::k_P);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::SteerMotor::k_IPrefKey,
        MotorConstants::SwerveModule::SteerMotor::k_I);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::SteerMotor::k_DPrefKey,
        MotorConstants::SwerveModule::SteerMotor::k_D);

    // Save the preference to the config
    slot_config.kP = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_PPrefKey);

    slot_config.kI = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_IPrefKey);

    slot_config.kD = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_DPrefKey);

    return slot_config;
}

ctre::phoenix6::configs::CANcoderConfiguration getCANCoderConfig()
{
    ctre::phoenix6::configs::CANcoderConfiguration config{};

    config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = units::turn_t{0.5};
    config.MagnetSensor.SensorDirection = ctre::phoenix6::signals::SensorDirectionValue::CounterClockwise_Positive;
    // Each cancoder object will need to put in place the angle offset

    return config;
}

static SwerveModule* GetFrontLeftSwerveModule()
{
    return NULL;
}

static SwerveModule* GetFrontRightSwerveModule()
{
    return NULL;
}

static SwerveModule* GetBackLeftSwerveModule()
{
    return NULL;
}

static SwerveModule* GetBackRightSwerveModule()
{
    return NULL;
}

