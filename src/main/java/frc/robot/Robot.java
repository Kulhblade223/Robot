package frc.robot;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DriveConstants;
import java.util.HashSet;
import java.util.Set;

public class Robot extends TimedRobot {
  private static final double kZeroToleranceDegrees = 6.0;
  private static final double kZeroTimeoutSeconds = 4.0;

  private boolean m_wheelsZeroed = false;
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftCanCoderCanId,
      DriveConstants.kFrontLeftChassisAngularOffset);
  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightCanCoderCanId,
      DriveConstants.kFrontRightChassisAngularOffset);
  private final MAXSwerveModule m_backLeft = new MAXSwerveModule(
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kRearLeftCanCoderCanId,
      DriveConstants.kBackLeftChassisAngularOffset);
  private final MAXSwerveModule m_backRight = new MAXSwerveModule(
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kRearRightTurningCanId,
      DriveConstants.kRearRightCanCoderCanId,
      DriveConstants.kBackRightChassisAngularOffset);

  private final MAXSwerveModule[] m_modules = {m_frontLeft, m_frontRight, m_backLeft, m_backRight};
  private final Pigeon2 m_pigeon = new Pigeon2(DriveConstants.kPigeonCanId);
  private final XboxController m_controller = new XboxController(0);
  private final Timer m_zeroTimer = new Timer();

  @Override
  public void robotInit() {
    Preferences.setBoolean("Gyro_Reversed", false);
    SmartDashboard.putData("Xbox Controller", m_controller);
    validateCanAssignments();
  }

  @Override
  public void robotPeriodic() {
    if (DriverStation.isDisabled() && m_controller.getBackButton() && m_controller.getStartButton()) {
      for (MAXSwerveModule module : m_modules) {
        module.captureZero();
      }
      SmartDashboard.putBoolean("Zero Saved", true);
    }
    SmartDashboard.putBoolean("Controller Connected", DriverStation.isJoystickConnected(0));
    SmartDashboard.putNumber("Gyro Heading (deg)", getHeading().getDegrees());
    reportModule("Front Left", m_frontLeft);
    reportModule("Front Right", m_frontRight);
    reportModule("Back Left", m_backLeft);
    reportModule("Back Right", m_backRight);
  }

  @Override
  public void disabledInit() {
    for (MAXSwerveModule module : m_modules) {
      module.stop();
    }
  }

  @Override
  public void teleopInit() {
    m_wheelsZeroed = false;
    m_pigeon.setYaw(0.0);
    // Baseline from-scratch mapping: no ad-hoc wheel flips.
  m_frontLeft.setDriveInverted(false);
  m_frontRight.setDriveInverted(false);
  m_backLeft.setDriveInverted(false);
  m_backRight.setDriveInverted(false);
  // Keep steering angle mapping consistent across all modules.
  m_frontLeft.setAngleMirrored(false);
    m_frontRight.setAngleMirrored(false);
    m_backLeft.setAngleMirrored(false);
  m_backRight.setAngleMirrored(false);
    for (MAXSwerveModule module : m_modules) {
      module.beginSteer();
      module.stop();
    }
    m_zeroTimer.restart();
  }

  @Override
  public void teleopPeriodic() {
    if (m_controller.getStartButtonPressed()) {
      m_pigeon.setYaw(0.0);
    }

    if (!m_wheelsZeroed) {
      m_wheelsZeroed = zeroWheels();
      return;
    }

    if (!DriverStation.isJoystickConnected(0)) {
      for (MAXSwerveModule module : m_modules) {
        module.stop();
      }
      return;
    }

    double xInput = -MathUtil.applyDeadband(m_controller.getLeftY(), 0.08);
    double yInput = -MathUtil.applyDeadband(m_controller.getLeftX(), 0.08);
    double rotInput = -MathUtil.applyDeadband(m_controller.getRightX(), 0.1);

    double xSpeed = xInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeed = yInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotSpeed = rotInput * DriveConstants.kMaxAngularSpeed;

    Rotation2d heading = getHeading();
    boolean fieldRelative = m_pigeon.getYaw().refresh(false).getStatus().isOK();
    SmartDashboard.putBoolean("Field Relative", fieldRelative);
    if (!fieldRelative) {
      for (MAXSwerveModule module : m_modules) {
        module.stop();
      }
      return;
    }
    ChassisSpeeds chassisSpeeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed, heading)
        : new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);

    chassisSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);

    SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, DriveConstants.kMaxSpeedMetersPerSecond);

    m_frontLeft.setDesiredState(states[0]);
    m_frontRight.setDesiredState(states[1]);
    m_backLeft.setDesiredState(states[2]);
    m_backRight.setDesiredState(states[3]);
  }

  /** Commands all wheels to chassis forward. Returns true when aligned or timed out. */
  private boolean zeroWheels() {
    boolean aligned = true;
    for (MAXSwerveModule module : m_modules) {
      module.setWheelAngle(new Rotation2d());
      if (!module.isCanCoderOk() || !module.isTurningOk()) {
        aligned = false;
        continue;
      }
      aligned &= Math.abs(module.getAngleDegrees()) < kZeroToleranceDegrees;
    }

    SmartDashboard.putBoolean("Wheels Zeroed", aligned);
    return aligned || m_zeroTimer.hasElapsed(kZeroTimeoutSeconds);
  }

  private Rotation2d getHeading() {
    double yawDeg = m_pigeon.getYaw().refresh(false).getValueAsDouble();
    SmartDashboard.putNumber("Pigeon Raw Yaw (deg)", yawDeg);
    return Rotation2d.fromDegrees(yawDeg);
  }

  private void validateCanAssignments() {
    int[] talonIds = {
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kRearRightTurningCanId
    };
    int[] canCoderIds = {
      DriveConstants.kFrontLeftCanCoderCanId,
      DriveConstants.kFrontRightCanCoderCanId,
      DriveConstants.kRearLeftCanCoderCanId,
      DriveConstants.kRearRightCanCoderCanId
    };

    Set<Integer> talonDupes = findDuplicates(talonIds);
    Set<Integer> canCoderDupes = findDuplicates(canCoderIds);

    if (!talonDupes.isEmpty() || !canCoderDupes.isEmpty()) {
      DriverStation.reportError(
          "Invalid same-type CAN IDs. Talon duplicates=" + talonDupes
              + ", CANcoder duplicates=" + canCoderDupes,
          false);
      SmartDashboard.putString(
          "CAN ID Error",
          "Talon dupes=" + talonDupes + ", CANcoder dupes=" + canCoderDupes);
    }
  }

  private Set<Integer> findDuplicates(int[] ids) {
    Set<Integer> seen = new HashSet<>();
    Set<Integer> dupes = new HashSet<>();
    for (int id : ids) {
      if (!seen.add(id)) {
        dupes.add(id);
      }
    }
    return dupes;
  }

  private void reportModule(String name, MAXSwerveModule module) {
  SmartDashboard.putBoolean(name + " Drive OK", module.isDrivingOk());
  SmartDashboard.putBoolean(name + " Steer OK", module.isTurningOk());
    SmartDashboard.putBoolean(name + " CANcoder OK", module.isCanCoderOk());
  SmartDashboard.putNumber(name + " Steer CAN", module.getTurningCanId());
    SmartDashboard.putNumber(name + " CANcoder", module.getCanCoderId());
    SmartDashboard.putNumber(name + " Angle", module.getAngleDegrees());
    SmartDashboard.putNumber(name + " Target", module.getTargetDegrees());
  }
}