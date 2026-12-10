package frc.robot;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DriveConstants;

public class Robot extends TimedRobot {
  private static final double kZeroToleranceDegrees = 2.0;
  private static final double kZeroTimeoutSeconds = 3.0;
  private boolean m_wheelsZeroed = false;
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(DriveConstants.kFrontLeftDrivingCanId, DriveConstants.kFrontLeftTurningCanId, DriveConstants.kFrontLeftCanCoderCanId, DriveConstants.kFrontLeftChassisAngularOffset);
  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(DriveConstants.kFrontRightDrivingCanId, DriveConstants.kFrontRightTurningCanId, DriveConstants.kFrontRightCanCoderCanId, DriveConstants.kFrontRightChassisAngularOffset);
  private final MAXSwerveModule m_backLeft = new MAXSwerveModule(DriveConstants.kRearLeftDrivingCanId, DriveConstants.kRearLeftTurningCanId, DriveConstants.kRearLeftCanCoderCanId, DriveConstants.kBackLeftChassisAngularOffset);
  private final MAXSwerveModule m_backRight = new MAXSwerveModule(DriveConstants.kRearRightDrivingCanId, DriveConstants.kRearRightTurningCanId, DriveConstants.kRearRightCanCoderCanId, DriveConstants.kBackRightChassisAngularOffset);
  private final Pigeon2 m_pigeon = new Pigeon2(DriveConstants.kPigeonCanId);
  private final XboxController m_controller = new XboxController(0);
  private final Timer m_timer = new Timer();
  private int m_healthDivider = 0;

  @Override
  public void robotInit() {
    zeroModulesToAbsolute();
    SmartDashboard.putData("Xbox Controller", m_controller);
  }

  @Override
  public void robotPeriodic() {
    SmartDashboard.putBoolean("Controller Connected", DriverStation.isJoystickConnected(0));
    SmartDashboard.putNumber("Left Joystick Y", m_controller.getLeftY());
    SmartDashboard.putNumber("Right Joystick X", m_controller.getRightX());
    SmartDashboard.putBoolean("Robot Enabled", DriverStation.isEnabled());
    SmartDashboard.putBoolean("Teleop", DriverStation.isTeleop());
    if (++m_healthDivider >= 25) {
      m_healthDivider = 0;
      reportModule("Front Left", m_frontLeft);
      reportModule("Front Right", m_frontRight);
      reportModule("Rear Left", m_backLeft);
      reportModule("Rear Right", m_backRight);
    }
  }

  /** Publishes drive, steer, and CANcoder health for one module. */
  private void reportModule(String name, MAXSwerveModule module) {
    SmartDashboard.putBoolean(name + " Drive OK", module.isDrivingOk());
    SmartDashboard.putBoolean(name + " Steer OK", module.isTurningOk());
    SmartDashboard.putBoolean(name + " CANcoder OK", module.isCanCoderOk());
  }

  @Override
  public void autonomousInit() {
    m_timer.restart();
  }

  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void teleopInit() {
    zeroModulesToAbsolute();
    m_wheelsZeroed = false;
    m_timer.restart();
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
    double xInput = -MathUtil.applyDeadband(m_controller.getLeftY(), 0.08);
    double yInput = -MathUtil.applyDeadband(m_controller.getLeftX(), 0.08);
    double rotInput = -MathUtil.applyDeadband(m_controller.getRightX(), 0.1);
    double xSpeed = xInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeed = yInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotSpeed = rotInput * DriveConstants.kMaxAngularSpeed;
    Rotation2d heading = m_pigeon.getRotation2d();
    if (DriveConstants.kGyroReversed) {
      heading = heading.unaryMinus();
    }
    boolean fieldRelative = m_pigeon.getYaw().getStatus().isOK();
    ChassisSpeeds chassisSpeeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed, heading)
        : new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);
    SmartDashboard.putBoolean("Field Relative", fieldRelative);
    SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(states[0]);
    m_frontRight.setDesiredState(states[1]);
    m_backLeft.setDesiredState(states[2]);
    m_backRight.setDesiredState(states[3]);
    SmartDashboard.putNumber("Gyro Heading (deg)", heading.getDegrees());
  }

  @Override
  public void testInit() {
  }

  @Override
  public void testPeriodic() {
  }

  private void zeroModulesToAbsolute() {
    m_frontLeft.syncTurningEncoderToAbsolute();
    m_frontRight.syncTurningEncoderToAbsolute();
    m_backLeft.syncTurningEncoderToAbsolute();
    m_backRight.syncTurningEncoderToAbsolute();
  }

  /** Commands all wheels to 0 degrees (chassis forward). Returns true when aligned or timed out. */
  private boolean zeroWheels() {
    MAXSwerveModule[] modules = {m_frontLeft, m_frontRight, m_backLeft, m_backRight};
    boolean aligned = true;
    for (MAXSwerveModule module : modules) {
      module.setWheelAngle(new Rotation2d());
      double degrees = MathUtil.inputModulus(module.getTurningEncoderAngle().getDegrees(), -180.0, 180.0);
      aligned &= Math.abs(degrees) < kZeroToleranceDegrees;
    }
    SmartDashboard.putBoolean("Wheels Zeroed", aligned);
    return aligned || m_timer.hasElapsed(kZeroTimeoutSeconds);
  }
}