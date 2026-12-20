package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.MotorConstants;
import frc.robot.subsystems.MotorSubsystem;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class MotorAutoTest {
  private static final double kLoopSeconds = 0.020;

  private MotorSubsystem m_motor;
  private double m_elapsedSeconds;

  @BeforeEach
  void setup() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    m_motor = new MotorSubsystem();
    m_elapsedSeconds = 0.0;
  }

  @AfterEach
  void teardown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    m_motor.close();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  private void step() {
    CommandScheduler.getInstance().run();
    SimHooks.stepTiming(kLoopSeconds);
    m_elapsedSeconds += kLoopSeconds;
  }

  @Test
  void autoVisitsEachTargetAndEndsHomeStopped() {
    Command auto = Autos.motorAuto(m_motor);
    auto.schedule();

    double peak = Double.NEGATIVE_INFINITY;
    double nextPrint = 0.0;
    while (auto.isScheduled() && m_elapsedSeconds < 20.0) {
      step();
      peak = Math.max(peak, m_motor.getPositionRotations());
      if (m_elapsedSeconds >= nextPrint) {
        System.out.printf(
            "TRACE t=%5.2f pos=%6.3f vel=%6.3f%n",
            m_elapsedSeconds,
            m_motor.getPositionRotations(),
            m_motor.getVelocityRotationsPerSecond());
        nextPrint += 0.25;
      }
    }
    System.out.printf("TRACE done t=%.2f peak=%.3f%n", m_elapsedSeconds, peak);

    assertFalse(auto.isScheduled(), "auto should finish");
    double allTimeouts = 3 * MotorConstants.kMoveTimeoutSeconds + 2 * AutoConstants.kPauseSeconds;
    assertTrue(m_elapsedSeconds < allTimeouts, "moves should finish by reaching their targets");
    assertEquals(AutoConstants.kFirstTargetRotations, peak, 0.25, "should reach the first target");
    assertEquals(0.0, m_motor.getPositionRotations(), MotorConstants.kPositionTolerance);

    for (int i = 0; i < 25; i++) {
      step();
    }
    assertEquals(0.0, m_motor.getPositionRotations(), MotorConstants.kPositionTolerance);
  }

  @Test
  void resetEncoderSticksInSimulation() {
    Command move = m_motor.goToPositionCommand(3.0);
    move.schedule();
    for (int i = 0; i < 100 && move.isScheduled(); i++) {
      step();
    }
    assertEquals(3.0, m_motor.getPositionRotations(), 0.1);

    m_motor.resetEncoder();
    step();
    assertEquals(0.0, m_motor.getPositionRotations(), 1e-3);
  }
}
