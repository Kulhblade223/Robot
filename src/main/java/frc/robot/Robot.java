package frc.robot;


import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.geometry.Translation2d; 
import edu.wpi.first.math.kinematics.SwerveDriveKinematics; 
import edu.wpi.first.math.util.Units;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import frc.robot.Constants.DriveConstants;
import frc.robot.MAXSwerveModule;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;





public class Robot extends TimedRobot
{
  // ========== CAN Device IDs ==========
  // Drive motor IDs (move the robot forward/backward)
  int frontRightDrive = 3;
  int frontLeftDrive = 0;
  int backRightDrive = 2;
  int backLeftDrive = 1;
 
  // Steer motor IDs (rotate the wheels left/right)
  int frontRightSteer = 6;
  int frontLeftSteer = 4 ;
  int backLeftSteer = 7;
  int backRightSteer = 5;
 
  // CANcoder IDs (absolute position sensors on steer wheels)
  int frontLeftCan = 0;
  int frontRightCan = 3;
  int backLeftCan = 1;
  int backRightCan = 2;

  private final double kTrackWidth = Units.inchesToMeters(26.5);
  private final double kWheelBase = Units.inchesToMeters(26.5);

  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(0, 4, 0, -Math.PI / 2);
  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(1, 6, 3, 0);
  private final MAXSwerveModule m_backLeft = new MAXSwerveModule(2, 7, 1, Math.PI);
  private final MAXSwerveModule m_backRight = new MAXSwerveModule(3, 5, 2, Math.PI / 2);




  // ========== Motor Objects ==========
  // Drive motors (left side)
  private final TalonFX m_frontRightDrive = new TalonFX(frontRightDrive);
  private final TalonFX m_backRightDrive = new TalonFX(backRightDrive);
  private final TalonFX m_frontLeftDrive = new TalonFX(frontLeftDrive);
  private final TalonFX m_backLeftDrive = new TalonFX(backLeftDrive);
 
  // Steer motors (rotate wheels to face desired direction)
  private final TalonFX m_frontRightSteer = new TalonFX(frontRightSteer);
  private final TalonFX m_backRightSteer = new TalonFX(backRightSteer);
  private final TalonFX m_frontLeftSteer = new TalonFX(frontLeftSteer);
  private final TalonFX m_backLeftSteer = new TalonFX(backLeftSteer);
 
  // Encoder sensors (read the current angle of each wheel)
  private final CANcoder m_frontLeftCoder = new CANcoder(frontLeftCan);
  private final CANcoder m_frontRightCoder = new CANcoder(frontRightCan);
  private final CANcoder m_backLeftCoder = new CANcoder(backLeftCan);
  private final CANcoder m_backRightCoder = new CANcoder(backRightCan);
  private final Pigeon2 m_pigeon = new Pigeon2(0);


  // ========== Drive Tuning Constants ==========
  private static final double maxDrivePower = 0.3;      // Max speed (0.0 to 1.0)
  private static final double maxSteerPower = 0.3;      // Max turn speed
 
  // ========== Wheel Zeroing Constants ==========
  private static final double kSteerKp = 0.8;           // P-gain: how strong to push toward zero
  private static final double kSteerMax = 0.2;          // Clamp output to ±0.2 to avoid jitter
  private static final double kSteerTolerance = 0.01;   // Tolerance: stop when within ±0.01 rotations
  private static final double kZeroTimeoutSec = 1.5;    // Auto-exit zeroing after 1.5 seconds
 
  // Unused field (can be removed if not needed)
  private final double driveBaseInt = 0;
 
  // ========== State Tracking ==========
  private boolean m_zeroingSteer = false;               // True while auto-zeroing wheels
  private double m_zeroStartSec = 0.0;                  // Timestamp when zeroing started






  // ========== Input Devices ==========
  // Xbox controller on USB port 0 (for driver input)
  private final XboxController m_controller = new XboxController(0);




  // ========== Timers ==========
  // Timer for autonomous mode (not currently used)
  private final Timer m_timer = new Timer();




  // ========== Robot Constructor ==========
  // Runs once when robot powers on — configure motor directions
  public Robot() {
    // ========== LEFT MOTORS CONFIGURATION ==========
    // Create config object for left motors
    TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    // Set direction: Clockwise = forward (INVERTED)
    leftConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    // Apply this config to BACK left motor only (front left drives opposite)
    m_backLeftDrive.getConfigurator().apply(leftConfig);
    // Front left needs opposite direction to match back left
    TalonFXConfiguration frontLeftConfig = new TalonFXConfiguration();
    frontLeftConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    m_frontLeftDrive.getConfigurator().apply(frontLeftConfig);




    // ========== RIGHT MOTORS CONFIGURATION ==========
    // Create config object for right motors
    TalonFXConfiguration rightConfig = new TalonFXConfiguration();
    // Set direction: CounterClockwise = forward (INVERTED from previous)
    rightConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    // Apply this config to BACK right motor only (front right drives opposite)
    m_backRightDrive.getConfigurator().apply(rightConfig);
    // Front right needs opposite direction to match back right
    TalonFXConfiguration frontRightConfig = new TalonFXConfiguration();
    frontRightConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    m_frontRightDrive.getConfigurator().apply(frontRightConfig);
  }




  // ========== Robot Initialization ==========
  // Called once when robot starts
  @Override
  public void robotInit() {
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
    // Enable wheel zeroing routine when teleop starts
    m_zeroingSteer = true;
    // Record the current time so we can timeout if wheels don't settle
    m_zeroStartSec = Timer.getFPGATimestamp();
  }


  // ========== Helper Methods ==========
 
  // Convert angle error to shortest path (-0.5 to +0.5 rotations)
  // Example: if wheel is at 0.9 rotations and target is 0.0, shortest path is -0.1 (not +0.9)
  private double wrapToHalfTurn(double error) {
    // If error > 0.5, subtract 1.0 to take shorter path
    while (error > 0.5) {
      error -= 1.0;
    }
    // If error < -0.5, add 1.0 to take shorter path
    while (error < -0.5) {
      error += 1.0;
    }
    return error;
  }


  // Clamp a value between min and max
  // Example: clamp(0.3, 0.0, 0.2) returns 0.2
  private double clamp(double value, double min, double max) {
    return Math.max(min, Math.min(max, value));
  }


  // Zero one steer wheel module to 0 degrees (straight ahead)
  // Returns true when aligned, false if still turning
  private boolean zeroOneModule(CANcoder coder, TalonFX steerMotor, String name) {
    // Read absolute encoder position (0.0 to 1.0 rotations)
    double pos = coder.getAbsolutePosition().getValueAsDouble();
    // Calculate error from target (0.0 = straight ahead)
    double error = wrapToHalfTurn(0.0 - pos);


    // Send current position and error to dashboard for debugging
    SmartDashboard.putNumber(name + " Pos", pos);
    SmartDashboard.putNumber(name + " Err", error);


    // Check if wheel is aligned (within tolerance)
    if (Math.abs(error) <= kSteerTolerance) {
      // Aligned! Stop the motor
      steerMotor.set(0.0);
      SmartDashboard.putNumber(name + " Cmd", 0.0);
      return true;  // Signal that this module is done
    }


    // Not aligned yet — calculate proportional output
    // kSteerKp = 0.8, so error of 0.1 gives output of 0.08
    double output = clamp(kSteerKp * error, -kSteerMax, kSteerMax);
    // Send command to motor (-0.2 to +0.2)
    steerMotor.set(output);
    SmartDashboard.putNumber(name + " Cmd", output);
    return false;  // Still turning
  }




  // ========== Teleoperated Driving ==========
  @Override
  public void teleopPeriodic() {


    // ========== WHEEL ZEROING PHASE ==========
    if (m_zeroingSteer) {
      // Zero each steer wheel independently toward 0 degrees
      boolean frDone = zeroOneModule(m_frontRightCoder, m_frontRightSteer, "FR");
      boolean flDone = zeroOneModule(m_frontLeftCoder, m_frontLeftSteer, "FL");
      boolean brDone = zeroOneModule(m_backRightCoder, m_backRightSteer, "BR");
      boolean blDone = zeroOneModule(m_backLeftCoder, m_backLeftSteer, "BL");


      // Stop all drive motors while zeroing (don't move forward yet)
     


      // Check if zeroing has timed out (1.5 seconds elapsed)
      boolean timeout = (Timer.getFPGATimestamp() - m_zeroStartSec) > kZeroTimeoutSec;
      // Check if driver pressed A button to skip zeroing
      boolean skipButton = m_controller.getAButton(); // hold A to skip zeroing


      // Send timeout/skip status to dashboard
      SmartDashboard.putBoolean("Zero Timeout", timeout);
      SmartDashboard.putBoolean("Zero Skip A", skipButton);


      // Exit zeroing mode if ALL modules aligned, OR timeout, OR driver pressed A
      if ((frDone && flDone && brDone && blDone) || timeout || skipButton) {
        m_zeroingSteer = false;  // Stop zeroing
        // Safety: Stop all steer motors
        m_frontRightSteer.set(0.0);
        m_frontLeftSteer.set(0.0);
        m_backRightSteer.set(0.0);
        m_backLeftSteer.set(0.0);
      }

      return;  // Skip normal drive until zeroing is done
    }

    // ========== FIELD-ORIENTED DRIVING PHASE ==========

    // Press START to re-zero the gyro: whichever way the robot faces now becomes "forward" on the field
    if (m_controller.getStartButton()) {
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
}


















