package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

public final class Constants {
  public static final class DriveConstants {
    // 1. Driving Parameters (Allowed maximum speeds, not physical capability limits)
    // Lower these (e.g., 1.0 m/s and 1.0 rad/s) during initial testing
    public static final double kMaxSpeedMetersPerSecond = 4.8;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // radians per second

    // 2. Chassis Configuration (Distance between centers of wheels in meters)
    public static final double kTrackWidth = Units.inchesToMeters(26.5); // Left-to-right
    public static final double kWheelBase = Units.inchesToMeters(26.5);  // Front-to-back

    // Module locations relative to robot center (+X is forward, +Y is left)
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),   // Front Left
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),  // Front Right
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),  // Rear Left
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2)  // Rear Right
    );

    // 3. Angular offsets (radians). Leave at 0 until the modules are calibrated.
    // Nonzero offsets make an uncalibrated wheel hunt instead of settling.
    public static final double kFrontLeftChassisAngularOffset = 0;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = 0;
    public static final double kBackRightChassisAngularOffset = 0;

    // 4. TalonFX CAN IDs. Order is front-left, front-right, rear-left, rear-right.
    public static final int kFrontLeftDrivingCanId = 0;
    public static final int kFrontRightDrivingCanId = 1;
    public static final int kRearLeftDrivingCanId = 2;
    public static final int kRearRightDrivingCanId = 3;

    public static final int kFrontLeftTurningCanId = 4;
    public static final int kFrontRightTurningCanId = 6;
    public static final int kRearLeftTurningCanId = 7;
    public static final int kRearRightTurningCanId = 5;

    // 5. CANcoder IDs, one per module, matched to that module's steer motor.
    public static final int kFrontLeftCanCoderCanId = 0;
    public static final int kFrontRightCanCoderCanId = 3;
    public static final int kRearLeftCanCoderCanId = 1;
    public static final int kRearRightCanCoderCanId = 2;

    // 6. Gyro CAN ID
    public static final int kPigeonCanId = 10;

    public static final boolean kGyroReversed = false;
  }

  public static final class ModuleConstants {
    // Pinion teeth on MAXSwerve module (12T = Low, 13T = Medium, 14T = High)
    public static final int kDrivingMotorPinionTeeth = 14;

    // Physical wheel & motor specs (3 inches for MAXSwerve, 4 inches for EasySwerve)
    public static final double kWheelDiameterMeters = Units.inchesToMeters(3.0);
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    public static final double kDrivingMotorFreeSpeedRps = 5676.0 / 60.0; // NEO free speed (5676 RPM)

    // 45 teeth on wheel bevel gear, 22 teeth on first-stage spur gear, 15 teeth on bevel pinion
    public static final double kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps =
        (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters) / kDrivingMotorReduction;
  }
}
