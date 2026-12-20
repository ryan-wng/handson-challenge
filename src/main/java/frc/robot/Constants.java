// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class MotorConstants {
    public static final int kMotorPWMPort = 0;
    public static final double kForwardSpeed = 0.5;
    public static final double kReverseSpeed = -0.5;

    public static final int kEncoderChannelA = 0;
    public static final int kEncoderChannelB = 1;
    public static final boolean kEncoderReversed = false;

    public static final double kEncoderCPR = 2048;

    // Simulation-only
    public static final double kGearing = 10.0;
    public static final double kMomentOfInertia = 0.001;
  }
}
