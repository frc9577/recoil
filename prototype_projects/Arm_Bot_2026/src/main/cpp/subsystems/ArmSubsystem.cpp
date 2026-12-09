// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/ArmSubsystem.h"

ArmSubsystem::ArmSubsystem() {


    SparkMaxConfig motorConfig;
   
    // Set conversion factor so that encoder returns the arm angle in degrees
    motorConfig.encoder.PositionConversionFactor(360.0/ArmConstants::kArmGearDivider);

    /*
    * Configure the closed loop controller. We want to make sure we set the
    * feedback sensor as the primary encoder.
    */
    motorConfig.closedLoop
        .SetFeedbackSensor(rev::spark::FeedbackSensor::kPrimaryEncoder)
        // Set PID values for position control. We don't need to pass a closed
        // loop slot, as it will default to slot 0.
        .P(ArmConstants::kArmP)
        .I(ArmConstants::kArmI)
        .D(ArmConstants::kArmD)
        .OutputRange(-1, 1);
      

    /*
    * Apply the configuration to the SPARK MAX.
    *
    * kResetSafeParameters is used to get the SPARK MAX to a known state. This
    * is useful in case the SPARK MAX is replaced.
    *
    * kPersistParameters is used to ensure the configuration is not lost when
    * the SPARK MAX loses power. This is useful for power cycles that may occur
    * mid-operation.
    */
    m_motorArm.Configure(motorConfig, rev::ResetMode::kResetSafeParameters,
                    rev::PersistMode::kPersistParameters);

    // Initialize dashboard values
    frc::SmartDashboard::SetDefaultNumber("Target Position", 0);
    frc::SmartDashboard::SetDefaultBoolean("Reset Encoder", false);
    frc::SmartDashboard::SetDefaultNumber("Current Position", 0);


    m_positionTarget = 0;
    m_encoderArm.SetPosition(0);




}

frc2::CommandPtr ArmSubsystem::ArmMethodCommand() {
  // Inline construction of command goes here.
  // Subsystem::RunOnce implicitly requires `this` subsystem.
  return RunOnce([/* this */] { /* one-time action goes here */ });
}

bool ArmSubsystem::ArmCondition() {
  // Query some boolean state, such as a digital sensor.
  return false;
}

void ArmSubsystem::Periodic() {
  // Implementation of subsystem periodic method goes here.
}

void ArmSubsystem::SimulationPeriodic() {
  // Implementation of subsystem simulation periodic method goes here.
}

void SetPosition(int TargetAngleDegrees) { 

}

int GetPosition(void) {
    return 0;
}

void ResetPosition(void) {

}
