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

namespace OperatorConstants {

inline constexpr int kDriverControllerPort = 0;


}  // namespace OperatorConstants

namespace ArmConstants {

inline constexpr int kArmMotorCANID = 40;
inline constexpr double kArmGearDivider = 50.0;

// Arm Rotations in degrees = (motor rotations / kArmGearDivider) * 360

inline constexpr double kArmP = 0.9;
inline constexpr double kArmI = 0.0;
inline constexpr double kArmD = 0.0;


}
