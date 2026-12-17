// Copyright (c) FRC Team 122. All Rights Reserved.

#include "subsystems/SwerveDrive.hpp"

#include <algorithm>

#include <frc/DriverStation.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/geometry/Translation2d.h>
#include <networktables/NetworkTableInstance.h>
#include <units/length.h>
#include <units/math.h>
#include <wpi/array.h>

#include "subsystems/AccelerationLimiter.hpp"

namespace {
frc::Translation2d ToTranslation(const SwerveGeometry::Point &p)
{
    return frc::Translation2d{units::meter_t{p.x}, units::meter_t{p.y}};
}
} // namespace

SwerveDrive::SwerveDrive(SwerveModule &frontLeft, SwerveModule &frontRight, SwerveModule &backLeft,
                         SwerveModule &backRight)
    : m_modules{&frontLeft, &frontRight, &backLeft, &backRight},
      m_kinematics{ToTranslation(DriveConstants::k_ModuleOffsets[0]), ToTranslation(DriveConstants::k_ModuleOffsets[1]),
                   ToTranslation(DriveConstants::k_ModuleOffsets[2]), ToTranslation(DriveConstants::k_ModuleOffsets[3])},
      m_measuredStatesPublisher{nt::NetworkTableInstance::GetDefault()
                                    .GetStructArrayTopic<frc::SwerveModuleState>("/Swerve/MeasuredStates")
                                    .Publish()},
      m_desiredStatesPublisher{nt::NetworkTableInstance::GetDefault()
                                   .GetStructArrayTopic<frc::SwerveModuleState>("/Swerve/DesiredStates")
                                   .Publish()},
      m_chassisSpeedsPublisher{nt::NetworkTableInstance::GetDefault()
                                   .GetStructTopic<frc::ChassisSpeeds>("/Swerve/ChassisSpeeds")
                                   .Publish()}
{
}

void SwerveDrive::Periodic()
{
    // While disabled, forget the target and restart the limit from where the robot really is,
    // so enabling never resumes an old command
    if (frc::DriverStation::IsDisabled())
    {
        m_target = frc::ChassisSpeeds{};
        m_lastCommanded = GetChassisSpeeds();
        m_xLock = false;
    }

    wpi::array<frc::SwerveModuleState, 4> states{wpi::empty_array};
    if (m_xLock)
    {
        // Point each wheel along the line from the center through it, with no speed
        for (size_t i = 0; i < states.size(); i++)
        {
            const auto &offset = DriveConstants::k_ModuleOffsets[i];
            states[i] = frc::SwerveModuleState{0_mps, frc::Rotation2d{offset.x, offset.y}};
        }
        // Releasing the lock starts from the real speeds
        m_lastCommanded = GetChassisSpeeds();
    }
    else
    {
        // Move the commanded speeds toward what the drive can actually do, without exceeding the
        // acceleration limits. Limiting toward an unreachable target would wind up and delay braking.
        m_lastCommanded = LimitAcceleration(m_lastCommanded, Achievable(m_target), DriveConstants::k_LoopPeriod,
                                            DriveConstants::k_maxAcceleration,
                                            DriveConstants::k_maxAngularAcceleration);

        // Turn them into wheel commands, scaled down together if any wheel would be too fast
        states = m_kinematics.ToSwerveModuleStates(m_lastCommanded);
        m_kinematics.DesaturateWheelSpeeds(&states, DriveConstants::k_maxTranslationalVelocity);
    }

    for (size_t i = 0; i < m_modules.size(); i++)
    {
        m_desiredStates[i] = states[i];
        m_modules[i]->SetDesiredState(states[i]);
    }

    for (auto *module : m_modules)
    {
        module->SwerveModulePeriodic();
    }

    m_measuredStatesPublisher.Set(GetModuleStates());
    m_desiredStatesPublisher.Set(m_desiredStates);
    m_chassisSpeedsPublisher.Set(GetChassisSpeeds());
}

frc::ChassisSpeeds SwerveDrive::Achievable(const frc::ChassisSpeeds &target) const
{
    frc::ChassisSpeeds capped = target;

    // Rotation within its maximum
    capped.omega = std::clamp(capped.omega, -DriveConstants::k_maxRotationalVelocity,
                              DriveConstants::k_maxRotationalVelocity);

    // Translation within its maximum, keeping the direction
    const auto translation = units::math::hypot(capped.vx, capped.vy);
    if (translation > DriveConstants::k_maxTranslationalVelocity)
    {
        const double scale = (DriveConstants::k_maxTranslationalVelocity / translation).value();
        capped.vx *= scale;
        capped.vy *= scale;
    }

    // Together, translation and rotation can still ask a wheel for more than it can do.
    // Scale the wheels down together, then read back the chassis speeds that produces.
    wpi::array<frc::SwerveModuleState, 4> states = m_kinematics.ToSwerveModuleStates(capped);
    m_kinematics.DesaturateWheelSpeeds(&states, DriveConstants::k_maxTranslationalVelocity);
    return m_kinematics.ToChassisSpeeds(states);
}

void SwerveDrive::SimulationPeriodic()
{
    for (auto *module : m_modules)
    {
        module->SimulationPeriodic();
    }
}

void SwerveDrive::Drive(frc::ChassisSpeeds robotRelative)
{
    m_target = robotRelative;
    m_xLock = false;
}

void SwerveDrive::Stop()
{
    Drive(frc::ChassisSpeeds{});
}

void SwerveDrive::XLock()
{
    m_xLock = true;
}

void SwerveDrive::ZeroEncoders()
{
    for (auto *module : m_modules)
    {
        module->SetEncoderZero();
    }
}

std::array<frc::SwerveModuleState, 4> SwerveDrive::GetModuleStates()
{
    return {m_modules[0]->GetCurrentState(), m_modules[1]->GetCurrentState(), m_modules[2]->GetCurrentState(),
            m_modules[3]->GetCurrentState()};
}

std::array<frc::SwerveModulePosition, 4> SwerveDrive::GetModulePositions()
{
    return {m_modules[0]->GetPosition(), m_modules[1]->GetPosition(), m_modules[2]->GetPosition(),
            m_modules[3]->GetPosition()};
}

frc::ChassisSpeeds SwerveDrive::GetChassisSpeeds()
{
    const auto states = GetModuleStates();
    return m_kinematics.ToChassisSpeeds(states[0], states[1], states[2], states[3]);
}

const frc::SwerveDriveKinematics<4> &SwerveDrive::GetKinematics() const
{
    return m_kinematics;
}
