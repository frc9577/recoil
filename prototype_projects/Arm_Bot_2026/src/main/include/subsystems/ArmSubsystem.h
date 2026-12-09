// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc2/command/CommandPtr.h>
#include <frc2/command/SubsystemBase.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <rev/config/SparkMaxConfig.h>
#include <rev/ClosedLoopTypes.h>
#include <rev/SparkMax.h>
#include <Constants.h>

using namespace rev::spark;


class ArmSubsystem : public frc2::SubsystemBase {
 public:
  ArmSubsystem();

  /**
   * Example command factory method.
   */
  frc2::CommandPtr ArmMethodCommand();

  /**
   * An example method querying a boolean state of the subsystem (for example, a
   * digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  bool ArmCondition();

  /**
   * Will be called periodically whenever the CommandScheduler runs.
   */
  void Periodic() override;

  /**
   * Will be called periodically whenever the CommandScheduler runs during
   * simulation.
   */
  void SimulationPeriodic() override;

  void SetPosition(int TargetAngleDegrees); 

  int GetPosition(void);

  int GetTargetPosition(void);

  void ResetPosition(void);

 private:
  SparkMax m_motorArm{ArmConstants::kArmMotorCANID, SparkMax::MotorType::kBrushless};
  SparkClosedLoopController m_closedLoopController =
      m_motorArm.GetClosedLoopController();
  SparkRelativeEncoder m_encoderArm = m_motorArm.GetEncoder();
  int m_positionTarget;

};
