// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.EncoderSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.MotorConstants;

/** A single-motor subsystem that can run forward, run in reverse, or stop. */
public class MotorSubsystem extends SubsystemBase {
  private final PWMSparkMax m_motor = new PWMSparkMax(MotorConstants.kMotorPWMPort);

  private final Encoder m_encoder =
      new Encoder(
          MotorConstants.kEncoderChannelA,
          MotorConstants.kEncoderChannelB,
          MotorConstants.kEncoderReversed);

  // Simulation, a physics model of the motor + gearbox, and a handle to fake encoder readings
  private final DCMotor m_gearbox = DCMotor.getNEO(1);
  private final DCMotorSim m_motorSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              m_gearbox, MotorConstants.kMomentOfInertia, MotorConstants.kGearing),
          m_gearbox);
  private final EncoderSim m_encoderSim = new EncoderSim(m_encoder);

  public MotorSubsystem() {
    m_encoder.setDistancePerPulse(1.0 / MotorConstants.kEncoderCPR);
  }

  public void forward() {
    m_motor.set(MotorConstants.kForwardSpeed);
  }

  public void reverse() {
    m_motor.set(MotorConstants.kReverseSpeed);
  }

  public void stop() {
    m_motor.stopMotor();
  }

  public double getPositionRotations() {
    return m_encoder.getDistance();
  }

  public double getVelocityRotationsPerSecond() {
    return m_encoder.getRate();
  }

  public void resetEncoder() {
    m_encoder.reset();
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

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Motor/Output", m_motor.get());
    SmartDashboard.putNumber("Motor/Position (rot)", getPositionRotations());
    SmartDashboard.putNumber("Motor/Velocity (rot per s)", getVelocityRotationsPerSecond());
  }

  @Override
  public void simulationPeriodic() {
    double volts =
        DriverStation.isEnabled() ? m_motor.get() * RobotController.getBatteryVoltage() : 0.0;
    m_motorSim.setInputVoltage(volts);
    m_motorSim.update(0.020); 

    m_encoderSim.setDistance(m_motorSim.getAngularPositionRotations());
    m_encoderSim.setRate(m_motorSim.getAngularVelocityRPM() / 60.0);
  }
}
