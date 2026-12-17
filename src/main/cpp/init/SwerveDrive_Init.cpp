/**
 * Implements the builder of the swerve drive object
 */

#include "Constants.hpp"
#include "init/SwerveDrive_Init.hpp"
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/CANcoder.hpp>
#include <frc/Errors.h>
#include <frc/Preferences.h>

// Swerve Drive CAN Bus
// TEMPORARY: no CANivore on this test setup, so use the roboRIO's built-in CAN bus.
// static ctre::phoenix6::CANBus NKCANBus{"NKCANivore"};
static ctre::phoenix6::CANBus NKCANBus = ctre::phoenix6::CANBus::RoboRIO();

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
static ctre::phoenix6::configs::TalonFXConfiguration getDriveMotorConfig();
static ctre::phoenix6::configs::TalonFXConfiguration getSteerMotorConfig(int encoderId);
static void applyCANCoderConfig(ctre::phoenix6::hardware::CANcoder &encoder);

// Create Swerve Module Functions

SwerveDrive *GetSwerveDrive()
{
    // The modules are never freed: like the hardware they wrap, they live as long as the program,
    // which the drive (holding references to them) requires.
    SwerveModule *frontLeft = GetFrontLeftSwerveModule();
    SwerveModule *frontRight = GetFrontRightSwerveModule();
    SwerveModule *backLeft = GetBackLeftSwerveModule();
    SwerveModule *backRight = GetBackRightSwerveModule();

    return new SwerveDrive(*frontLeft, *frontRight, *backLeft, *backRight);
}

ctre::phoenix6::configs::TalonFXConfiguration getDriveMotorConfig()
{
    ctre::phoenix6::configs::TalonFXConfiguration config{};

    config.Slot0 = getDriveMotorSlot0Configs();

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SwerveModuleConstants::k_DriveSupplyCurrentLimit;
    config.CurrentLimits.SupplyCurrentLowerLimit = SwerveModuleConstants::k_DriveSupplyCurrentLowerLimit;
    config.CurrentLimits.SupplyCurrentLowerTime = SwerveModuleConstants::k_DriveSupplyCurrentLowerTime;

    config.MotorOutput.Inverted = SwerveModuleConstants::k_DriveMotorInverted;
    config.MotorOutput.NeutralMode = SwerveModuleConstants::k_DriveNeutralMode;

    // Report wheel rotations instead of motor rotations
    config.Feedback.SensorToMechanismRatio = SwerveModuleConstants::k_DriveGearRatio;

    return config;
}

ctre::phoenix6::configs::TalonFXConfiguration getSteerMotorConfig(int encoderId)
{
    ctre::phoenix6::configs::TalonFXConfiguration config{};

    config.Slot0 = getSteerMotorSlot0Configs();

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SwerveModuleConstants::k_SteerSupplyCurrentLimit;
    config.CurrentLimits.SupplyCurrentLowerLimit = SwerveModuleConstants::k_SteerSupplyCurrentLowerLimit;
    config.CurrentLimits.SupplyCurrentLowerTime = SwerveModuleConstants::k_SteerSupplyCurrentLowerTime;

    config.MotorOutput.Inverted = SwerveModuleConstants::k_SteerMotorInverted;
    config.MotorOutput.NeutralMode = SwerveModuleConstants::k_SteerNeutralMode;

    // Steer position comes from the CANcoder, fused with the motor's own rotor
    config.Feedback.FeedbackRemoteSensorID = encoderId;
    config.Feedback.FeedbackSensorSource = ctre::phoenix6::signals::FeedbackSensorSourceValue::FusedCANcoder;
    config.Feedback.SensorToMechanismRatio = SwerveModuleConstants::k_SteerSensorToMechanismRatio;
    config.Feedback.RotorToSensorRatio = SwerveModuleConstants::k_SteerGearRatio;
    config.ClosedLoopGeneral.ContinuousWrap = true;

    return config;
}

void applyCANCoderConfig(ctre::phoenix6::hardware::CANcoder &encoder)
{
    // Start from what the CANcoder already holds so the stored zero point (MagnetOffset)
    // is not wiped on every boot; only change the fields this robot defines.
    ctre::phoenix6::configs::CANcoderConfiguration config{};
    const auto status = encoder.GetConfigurator().Refresh(config, SwerveModuleConstants::k_ConfigTimeout);
    if (!status.IsOK())
    {
        // Applying a default config here would reset the stored zero point to 0.
        FRC_ReportWarning("CANcoder {} config refresh failed, config not applied: {}",
                          encoder.GetDeviceID(), status.GetName());
        return;
    }

    const auto desired = getCANCoderConfig();
    config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = desired.MagnetSensor.AbsoluteSensorDiscontinuityPoint;
    config.MagnetSensor.SensorDirection = desired.MagnetSensor.SensorDirection;

    encoder.GetConfigurator().Apply(config, SwerveModuleConstants::k_ConfigTimeout);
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

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::SteerMotor::k_SPrefKey,
        MotorConstants::SwerveModule::SteerMotor::k_S);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::SteerMotor::k_VPrefKey,
        MotorConstants::SwerveModule::SteerMotor::k_V);

    frc::Preferences::InitDouble(
        MotorConstants::SwerveModule::SteerMotor::k_APrefKey,
        MotorConstants::SwerveModule::SteerMotor::k_A);

    // Save the preference to the config
    slot_config.kP = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_PPrefKey);

    slot_config.kI = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_IPrefKey);

    slot_config.kD = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_DPrefKey);

    slot_config.kS = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_SPrefKey);

    slot_config.kV = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_VPrefKey);

    slot_config.kA = frc::Preferences::GetDouble(
        MotorConstants::SwerveModule::SteerMotor::k_APrefKey);

    return slot_config;
}

ctre::phoenix6::configs::CANcoderConfiguration getCANCoderConfig()
{
    ctre::phoenix6::configs::CANcoderConfiguration config{};

    config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = SwerveModuleConstants::k_CANcoderDiscontinuityPoint;
    config.MagnetSensor.SensorDirection = SwerveModuleConstants::k_CANcoderSensorDirection;
    // The zero point (MagnetOffset) is not set here; SwerveModule::SetEncoderZero() captures it.

    return config;
}

SwerveModule* GetFrontLeftSwerveModule()
{
    FL_Drive_Motor.GetConfigurator().Apply(getDriveMotorConfig(), SwerveModuleConstants::k_ConfigTimeout);
    FL_Steer_Motor.GetConfigurator().Apply(
        getSteerMotorConfig(FL_Encoder.GetDeviceID()), SwerveModuleConstants::k_ConfigTimeout);
    applyCANCoderConfig(FL_Encoder);

    FL_Drive_Motor.SetPosition(0_tr, SwerveModuleConstants::k_ConfigTimeout);

    return new SwerveModule(
        DriveConstants::k_FrontLeftModuleID,
        FL_Drive_Motor,
        FL_Steer_Motor,
        FL_Encoder,
        SwerveModuleConstants::k_DriveGearRatio,
        SwerveModuleConstants::k_SteerGearRatio,
        PhysicalConstants::k_swerveDriveWheelRadius.value(),
        std::string(DriveConstants::k_FrontLeftModuleName));
}

SwerveModule* GetFrontRightSwerveModule()
{
    FR_Drive_Motor.GetConfigurator().Apply(getDriveMotorConfig(), SwerveModuleConstants::k_ConfigTimeout);
    FR_Steer_Motor.GetConfigurator().Apply(
        getSteerMotorConfig(FR_Encoder.GetDeviceID()), SwerveModuleConstants::k_ConfigTimeout);
    applyCANCoderConfig(FR_Encoder);

    FR_Drive_Motor.SetPosition(0_tr, SwerveModuleConstants::k_ConfigTimeout);

    return new SwerveModule(
        DriveConstants::k_FrontRightModuleID,
        FR_Drive_Motor,
        FR_Steer_Motor,
        FR_Encoder,
        SwerveModuleConstants::k_DriveGearRatio,
        SwerveModuleConstants::k_SteerGearRatio,
        PhysicalConstants::k_swerveDriveWheelRadius.value(),
        std::string(DriveConstants::k_FrontRightModuleName));
}

SwerveModule* GetBackLeftSwerveModule()
{
    BL_Drive_Motor.GetConfigurator().Apply(getDriveMotorConfig(), SwerveModuleConstants::k_ConfigTimeout);
    BL_Steer_Motor.GetConfigurator().Apply(
        getSteerMotorConfig(BL_Encoder.GetDeviceID()), SwerveModuleConstants::k_ConfigTimeout);
    applyCANCoderConfig(BL_Encoder);

    BL_Drive_Motor.SetPosition(0_tr, SwerveModuleConstants::k_ConfigTimeout);

    return new SwerveModule(
        DriveConstants::k_BackLeftModuleID,
        BL_Drive_Motor,
        BL_Steer_Motor,
        BL_Encoder,
        SwerveModuleConstants::k_DriveGearRatio,
        SwerveModuleConstants::k_SteerGearRatio,
        PhysicalConstants::k_swerveDriveWheelRadius.value(),
        std::string(DriveConstants::k_BackLeftModuleName));
}

SwerveModule* GetBackRightSwerveModule()
{
    BR_Drive_Motor.GetConfigurator().Apply(getDriveMotorConfig(), SwerveModuleConstants::k_ConfigTimeout);
    BR_Steer_Motor.GetConfigurator().Apply(
        getSteerMotorConfig(BR_Encoder.GetDeviceID()), SwerveModuleConstants::k_ConfigTimeout);
    applyCANCoderConfig(BR_Encoder);

    BR_Drive_Motor.SetPosition(0_tr, SwerveModuleConstants::k_ConfigTimeout);

    return new SwerveModule(
        DriveConstants::k_BackRightModuleID,
        BR_Drive_Motor,
        BR_Steer_Motor,
        BR_Encoder,
        SwerveModuleConstants::k_DriveGearRatio,
        SwerveModuleConstants::k_SteerGearRatio,
        PhysicalConstants::k_swerveDriveWheelRadius.value(),
        std::string(DriveConstants::k_BackRightModuleName));
}

