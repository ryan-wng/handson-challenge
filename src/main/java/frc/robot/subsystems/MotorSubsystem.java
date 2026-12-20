// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.MotorConstants;

/** A single-motor subsystem that can run forward, run in reverse, or stop. */
public class MotorSubsystem extends SubsystemBase {
  private final PWMSparkMax m_motor = new PWMSparkMax(MotorConstants.kMotorPWMPort);

  public MotorSubsystem() {}

  public void forward() {
    m_motor.set(MotorConstants.kForwardSpeed);
  }

  public void reverse() {
    m_motor.set(MotorConstants.kReverseSpeed);
  }

  public void stop() {
    m_motor.stopMotor();
  }

  public Command forwardCommand() {
    return startEnd(this::forward, this::stop);
  }

  public Command reverseCommand() {
    return startEnd(this::reverse, this::stop);
  }

  public Command stopCommand() {
    return runOnce(this::stop);
  }
}
