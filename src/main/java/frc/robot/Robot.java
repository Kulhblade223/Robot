package frc.robot;

import com.ctre.phoenix6.hardware.CANcoder;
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

public class Robot extends TimedRobot {
  private static final double kZeroToleranceDegrees = 6.0;
  private static final double kZeroTimeoutSeconds = 5.0;
  private boolean m_wheelsZeroed = false;
  private boolean m_gyroReversed = false;
  private boolean m_rotationReversed = false;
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
  private final Timer m_timer = new Timer();
  private int m_healthDivider = 0;
  private final CANcoder[] m_probeCoders = {
    new CANcoder(0), new CANcoder(1), new CANcoder(2), new CANcoder(3)
  };
  private final double[] m_probeStart = new double[4];
  private final Timer m_probeTimer = new Timer();
  private int m_probeIndex = 0;
  private int m_probePhase = 0;
  private boolean m_probeDone = false;

  @Override
  public void robotInit() {
    // One-time reset so earlier experiments with the toggles cannot leave a bad combination.
    if (!Preferences.getBoolean("Settings_Reset_V3", false)) {
      Preferences.setBoolean("Angles_Mirrored", false);
      Preferences.setBoolean("Gyro_Reversed", false);
      Preferences.setBoolean("Rotation_Reversed", false);
      Preferences.setBoolean("Settings_Reset_V3", true);
    }
    // Rear CANcoders count opposite to the front ones, so their angles are mirrored by default.
    for (int i = 0; i < m_modules.length; i++) {
      Preferences.initBoolean("Mirror_Module_" + i, i >= 2);
    }
    Preferences.initBoolean("Gyro_Reversed", DriveConstants.kGyroReversed);
    for (int i = 0; i < m_modules.length; i++) {
      Preferences.initBoolean("Drive_Invert_Module_" + i, false);
    }
    // One-time known-good setup. Standard stick signs, no drive reversals. Front wheel angles
    // are normal and the rear wheel angles (back left 2, back right 3) are mirrored.
    if (!Preferences.getBoolean("Settings_Reset_V7", false)) {
      for (int i = 0; i < m_modules.length; i++) {
        Preferences.setBoolean("Mirror_Module_" + i, i >= 2);
        Preferences.setBoolean("Drive_Invert_Module_" + i, false);
      }
      Preferences.setBoolean("Gyro_Reversed", false);
      Preferences.setBoolean("Rotation_Reversed", false);
      Preferences.setBoolean("Settings_Reset_V7", true);
    }
    Preferences.initBoolean("Rotation_Reversed", false);
    // One-time: the gyro direction was wrong (driving broke once the robot rotated).
    if (!Preferences.getBoolean("Settings_Reset_V8", false)) {
      Preferences.setBoolean("Gyro_Reversed", true);
      Preferences.setBoolean("Settings_Reset_V8", true);
    }
    // One-time: front right (1) and back left (2) steered opposite to the other two wheels.
    if (!Preferences.getBoolean("Settings_Reset_V9", false)) {
      for (int i = 0; i < m_modules.length; i++) {
        Preferences.setBoolean("Mirror_Module_" + i, i == 1 || i == 3);
      }
      Preferences.setBoolean("Settings_Reset_V9", true);
    }
    // One-time: back left (2) and back right (3) pointed the wrong way when strafing.
    if (!Preferences.getBoolean("Settings_Reset_V10", false)) {
      for (int i = 0; i < m_modules.length; i++) {
        Preferences.setBoolean("Mirror_Module_" + i, i == 1 || i == 2);
      }
      Preferences.setBoolean("Settings_Reset_V10", true);
    }
    // One-time: back left is right; front right and back right flipped from the last attempt.
    if (!Preferences.getBoolean("Settings_Reset_V11", false)) {
      for (int i = 0; i < m_modules.length; i++) {
        Preferences.setBoolean("Mirror_Module_" + i, i == 2 || i == 3);
      }
      Preferences.setBoolean("Settings_Reset_V11", true);
    }
    SmartDashboard.putData("Xbox Controller", m_controller);
  }

  @Override
  public void robotPeriodic() {
    if (DriverStation.isDisabled() && m_controller.getBackButtonPressed()
        && m_controller.getStartButton()) {
      for (MAXSwerveModule module : m_modules) {
        module.captureZero();
      }
      SmartDashboard.putBoolean("Zero Saved", true);
    }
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

  @Override
  public void disabledInit() {
    for (MAXSwerveModule module : m_modules) {
      module.stop();
    }
  }

  @Override
  public void teleopInit() {
    m_wheelsZeroed = false;
    m_gyroReversed = Preferences.getBoolean("Gyro_Reversed", DriveConstants.kGyroReversed);
    m_rotationReversed = Preferences.getBoolean("Rotation_Reversed", false);
    for (int i = 0; i < m_modules.length; i++) {
      m_modules[i].setAngleMirrored(Preferences.getBoolean("Mirror_Module_" + i, i >= 2));
      m_modules[i].setDriveInverted(Preferences.getBoolean("Drive_Invert_Module_" + i, false));
      m_modules[i].beginSteer();
      m_modules[i].stop();
    }
    m_timer.restart();
  }

  @Override
  public void teleopPeriodic() {
    if (m_controller.getStartButtonPressed()) {
      m_pigeon.setYaw(0.0);
    }
    if (m_controller.getBackButtonPressed() && m_controller.getStartButton()) {
      m_gyroReversed = !m_gyroReversed;
      Preferences.setBoolean("Gyro_Reversed", m_gyroReversed);
    }
    SmartDashboard.putBoolean("Gyro Reversed", m_gyroReversed);
    SmartDashboard.putBoolean("Rotation Reversed", m_rotationReversed);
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
    // Wheel check (robot stays put): hold LEFT BUMPER, then press the D-pad.
    // Up = all wheels forward, Left = all wheels pointing to the robot's left,
    // Right = pointing right. While holding, X/Y/A/B flip the angle direction of one wheel:
    // X = front left, Y = front right, A = back left, B = back right.
    if (m_controller.getLeftBumperButton()) {
      boolean[] pressed = {
        m_controller.getXButtonPressed(), m_controller.getYButtonPressed(),
        m_controller.getAButtonPressed(), m_controller.getBButtonPressed()
      };
      for (int i = 0; i < m_modules.length; i++) {
        if (pressed[i]) {
          m_modules[i].setAngleMirrored(!m_modules[i].isAngleMirrored());
          Preferences.setBoolean("Mirror_Module_" + i, m_modules[i].isAngleMirrored());
        }
      }
      int pov = m_controller.getPOV();
      Rotation2d angle = pov == 270 ? Rotation2d.fromDegrees(90)
          : pov == 90 ? Rotation2d.fromDegrees(-90)
          : pov == 180 ? Rotation2d.fromDegrees(180)
          : new Rotation2d();
      for (MAXSwerveModule module : m_modules) {
        module.setWheelAngle(angle);
      }
      return;
    }
    // Drive direction: hold RIGHT BUMPER while driving and press a button to reverse that
    // wheel's drive roller. X = front left, Y = front right, A = back left, B = back right.

    double xInput = -MathUtil.applyDeadband(m_controller.getLeftY(), 0.08);
    double yInput = -MathUtil.applyDeadband(m_controller.getLeftX(), 0.08);
    double rotInput = -MathUtil.applyDeadband(m_controller.getRightX(), 0.1);
    if (m_rotationReversed) {
      rotInput = -rotInput;
    }
    double xSpeed = xInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeed = yInput * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotSpeed = rotInput * DriveConstants.kMaxAngularSpeed;
    Rotation2d heading = Rotation2d.fromDegrees(m_pigeon.getYaw().refresh().getValueAsDouble());
    if (m_gyroReversed) {
      heading = heading.unaryMinus();
    }
    boolean fieldRelative = m_pigeon.getYaw().getStatus().isOK();
    ChassisSpeeds chassisSpeeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed, heading)
        : new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);
    SmartDashboard.putBoolean("Field Relative", fieldRelative);
    chassisSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);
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
    m_probeIndex = 0;
    m_probePhase = 0;
    m_probeDone = false;
    for (MAXSwerveModule module : m_modules) {
      module.stop();
    }
    SmartDashboard.putString("Steer Mapping", "Running");
  }

  /** Test mode: finds which CANcoder each steer motor moves and which way, then saves it. */
  @Override
  public void testPeriodic() {
    if (m_probeDone) {
      return;
    }
    if (m_probeIndex >= m_modules.length) {
      m_probeDone = true;
      for (MAXSwerveModule module : m_modules) {
        module.stop();
      }
      SmartDashboard.putString("Steer Mapping", "Saved. Restart robot code, then press Back to zero.");
      DriverStation.reportWarning("Steer mapping saved. Restart robot code, then re-zero with Back.", false);
      return;
    }
    MAXSwerveModule module = m_modules[m_probeIndex];
    if (m_probePhase == 0) {
      for (int i = 0; i < m_probeCoders.length; i++) {
        m_probeStart[i] = m_probeCoders[i].getAbsolutePosition().refresh().getValueAsDouble();
      }
      module.pulseSteer(2.0);
      m_probeTimer.restart();
      m_probePhase = 1;
    } else if (m_probePhase == 1) {
      if (!m_probeTimer.hasElapsed(0.3)) {
        module.pulseSteer(2.0);
        return;
      }
      module.stop();
      int best = -1;
      double bestMagnitude = 0.01;
      double bestDelta = 0.0;
      for (int i = 0; i < m_probeCoders.length; i++) {
        double now = m_probeCoders[i].getAbsolutePosition().refresh().getValueAsDouble();
        double delta = MathUtil.inputModulus(now - m_probeStart[i], -0.5, 0.5);
        if (Math.abs(delta) > bestMagnitude) {
          bestMagnitude = Math.abs(delta);
          best = i;
          bestDelta = delta;
        }
      }
      String key = "Steer_" + module.getTurningCanId();
      if (best >= 0) {
        Preferences.setInt(key + "_CANcoder", best);
        Preferences.setBoolean(key + "_Invert", bestDelta < 0.0);
        SmartDashboard.putString(key, "CANcoder " + best + (bestDelta < 0.0 ? " reversed" : " normal"));
      } else {
        DriverStation.reportWarning("Steer " + module.getTurningCanId() + " moved no CANcoder", false);
        SmartDashboard.putString(key, "no CANcoder moved");
      }
      m_probeTimer.restart();
      m_probePhase = 2;
    } else if (m_probeTimer.hasElapsed(0.5)) {
      m_probeIndex++;
      m_probePhase = 0;
    }
  }

  /** Commands all wheels to chassis forward. Returns true when aligned or timed out. */
  private boolean zeroWheels() {
    boolean aligned = true;
    for (MAXSwerveModule module : m_modules) {
      module.setWheelAngle(new Rotation2d());
      if (!module.isCanCoderOk() || !module.isSteerHealthy()) {
        aligned = false;
        continue;
      }
      aligned &= Math.abs(module.getAngleDegrees()) < kZeroToleranceDegrees;
    }
    SmartDashboard.putBoolean("Wheels Zeroed", aligned);
    return aligned || m_timer.hasElapsed(kZeroTimeoutSeconds);
  }

  private void reportModule(String name, MAXSwerveModule module) {
    SmartDashboard.putBoolean(name + " Drive OK", module.isDrivingOk());
    SmartDashboard.putBoolean(name + " Steer OK", module.isTurningOk());
    SmartDashboard.putBoolean(name + " CANcoder OK", module.isCanCoderOk());
    SmartDashboard.putNumber(name + " CANcoder", module.getCanCoderId());
    SmartDashboard.putNumber(name + " Steer CAN", module.getTurningCanId());
    SmartDashboard.putNumber(name + " Angle", module.getAngleDegrees());
    SmartDashboard.putNumber(name + " Target", module.getTargetDegrees());
  }
}