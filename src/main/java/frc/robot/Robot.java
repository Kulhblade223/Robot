package frc.robot;




import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;


import edu.wpi.first.math.kinematics.SwerveDriveKinematics;


import frc.robot.Constants.DriveConstants;


import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;










public class Robot extends TimedRobot
{
  // ========== Swerve Modules ==========
  // Each MAXSwerveModule creates its own SparkMax motors and CANcoder internally
  // Constructor: MAXSwerveModule(drivingCANId, turningCANId, cancoderCANId, chassisAngularOffset)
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


  // ========== Gyroscope ==========
  // Pigeon2 IMU mounted on CAN bus ID 0 for heading/rotation tracking
  private final Pigeon2 m_pigeon = new Pigeon2(DriveConstants.kPigeonCanId);




  // ========== Wheel Zeroing Constants ==========
  // (Unused - MAXSwerveModule handles zeroing internally)
 
  // ========== State Tracking ==========
  // (Unused - MAXSwerveModule handles everything)












  // ========== Input Devices ==========
  // Xbox controller on USB port 0 (for driver input)
  private final XboxController m_controller = new XboxController(0);


  // ========== Timers ==========
  // Timer for autonomous mode (not currently used)
  private final Timer m_timer = new Timer();


  // ========== Robot Initialization ==========
  // Called once when robot starts
  @Override
  public void robotInit() {
    zeroModulesToAbsolute();
    // Send controller info to SmartDashboard for monitoring
    SmartDashboard.putData("Xbox Controller", m_controller);
  }








  // ========== Continuous Updates ==========
  // Runs every robot cycle (~50 Hz)
  @Override
  public void robotPeriodic() {
    // Read left stick Y (forward/backward) and display it
    SmartDashboard.putNumber("Left Joystick Y", m_controller.getLeftY());
    // Read right stick X (rotation) and display it
    SmartDashboard.putNumber("Right Joystick X", m_controller.getRightX());
  }








  // ========== Autonomous Mode ==========
  // Autonomous initialization
  @Override
  public void autonomousInit() {
    // Start the autonomous timer
    m_timer.restart();
  }








  // Autonomous routine (runs every ~50ms during autonomous)
  @Override
  public void autonomousPeriodic() {
    // Currently empty — add auto code here if needed
  }








  // ========== Teleoperated Mode ==========
  // Teleoperated initialization
  @Override
  public void teleopInit() {
    zeroModulesToAbsolute();
  }


  // ========== Teleoperated Driving ==========
  @Override
  public void teleopPeriodic() {
    // Press START to re-zero the gyro: whichever way the robot faces now becomes "forward" on the field
    if (m_controller.getStartButtonPressed()) {
      m_pigeon.setYaw(0.0);
    }


    // Read joystick inputs with deadband (ignores small stick drift)
    double xInput = -MathUtil.applyDeadband(m_controller.getLeftY(), 0.08);   // Forward (+X)
    double yInput = -MathUtil.applyDeadband(m_controller.getLeftX(), 0.08);   // Left (+Y)
    double rotInput = -MathUtil.applyDeadband(m_controller.getRightX(), 0.1); // CCW rotation (+Omega)


    // Scale inputs to physical max velocities (m/s and rad/s)
    double xSpeed = xInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeed = yInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotSpeed = rotInput * DriveConstants.kMaxAngularSpeed;


    // Get robot heading from the Pigeon (CCW-positive), flip if gyro is mounted reversed
    Rotation2d heading = m_pigeon.getRotation2d();
    if (DriveConstants.kGyroReversed) {
      heading = heading.unaryMinus();
    }


    // Convert field-relative speeds to robot-relative ChassisSpeeds using the gyro heading
    ChassisSpeeds chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
        xSpeed, ySpeed, rotSpeed, heading);


    // Convert chassis speeds into an individual state (speed + angle) for each module
    // Order matches kDriveKinematics: FL, FR, BL, BR
    SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds);


    // If any wheel is asked to go faster than possible, scale all speeds down proportionally
    SwerveDriveKinematics.desaturateWheelSpeeds(states, DriveConstants.kMaxSpeedMetersPerSecond);


    // Send each desired state to its module
    m_frontLeft.setDesiredState(states[0]);
    m_frontRight.setDesiredState(states[1]);
    m_backLeft.setDesiredState(states[2]);
    m_backRight.setDesiredState(states[3]);


    // Show heading on the dashboard for debugging
    SmartDashboard.putNumber("Gyro Heading (deg)", heading.getDegrees());
  }








  // ========== Test Mode (not used in competition) ==========
  // Test initialization
  @Override
  public void testInit() {}








  // Test periodic
  @Override
  public void testPeriodic() {}

  private void zeroModulesToAbsolute() {
    m_frontLeft.syncTurningEncoderToAbsolute();
    m_frontRight.syncTurningEncoderToAbsolute();
    m_backLeft.syncTurningEncoderToAbsolute();
    m_backRight.syncTurningEncoderToAbsolute();
  }
}


