package frc.robot;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Timer;

/**
 * TalonFX swerve module. Steering is a TalonFX position loop on that module's CANcoder.
 * The loop runs in the motor controller, so the wheel can settle instead of hunting.
 */
public class MAXSwerveModule {
  private static final int kDrivingMotorPinionTeeth = 14;
  private static final double kWheelDiameterMeters = Units.inchesToMeters(3.0);
  private static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
  private static final double kDrivingMotorFreeSpeedRps = 6000.0 / 60.0;
  private static final double kDrivingMotorReduction = (45.0 * 22.0) / (kDrivingMotorPinionTeeth * 15.0);
  private static final double kSteerGearRatio = 46.42;
  private static final double kHoldDegrees = 6.0;
  private static final double kWrongWayDegrees = 10.0;

  private final TalonFX m_drivingMotor;
  private final TalonFX m_turningMotor;
  private final CANcoder m_canCoder;
  private final VelocityVoltage m_driveRequest = new VelocityVoltage(0).withSlot(0);
  private final PositionVoltage m_steerRequest = new PositionVoltage(0).withSlot(0);
  private final NeutralOut m_neutral = new NeutralOut();
  private final VoltageOut m_probeVoltage = new VoltageOut(0);
  private final String m_zeroKey;
  private double m_zeroOffset;
  private boolean m_steerHealthy = true;
  private boolean m_angleMirrored;
  private boolean m_driveInverted;
  private double m_lastTargetDegrees;
  private boolean m_watchArmed;
  private boolean m_steerFlipped;
  private double m_watchStart = Double.NaN;
  private double m_watchError;

  public MAXSwerveModule(
      int drivingCANId, int turningCANId, int cancoderCANId, double chassisAngularOffset) {
    m_drivingMotor = new TalonFX(drivingCANId);
    m_turningMotor = new TalonFX(turningCANId);
    int coderId = cancoderCANId;
    boolean steerInvert = false;
    m_canCoder = new CANcoder(coderId);
    m_zeroKey = "Zero_CANcoder_" + coderId;
    m_zeroOffset = Preferences.getDouble(
        m_zeroKey, Rotation2d.fromRadians(chassisAngularOffset).getRotations());

    TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    m_drivingMotor.getConfigurator().refresh(driveConfig);
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimit = 40;
    driveConfig.Feedback.SensorToMechanismRatio = kDrivingMotorReduction;
    driveConfig.Slot0.kP = 0.1;
    driveConfig.Slot0.kV = 12.0 / (kDrivingMotorFreeSpeedRps / kDrivingMotorReduction);
    reportConfig(drivingCANId, m_drivingMotor.getConfigurator().apply(driveConfig));

    TalonFXConfiguration steerConfig = new TalonFXConfiguration();
    steerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    steerConfig.MotorOutput.Inverted = steerInvert
        ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    steerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    steerConfig.CurrentLimits.SupplyCurrentLimit = 40;
    steerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    steerConfig.CurrentLimits.StatorCurrentLimit = 60;
    steerConfig.Voltage.PeakForwardVoltage = 8.0;
    steerConfig.Voltage.PeakReverseVoltage = -8.0;
    steerConfig.Feedback.withRemoteCANcoder(m_canCoder);
    steerConfig.Feedback.SensorToMechanismRatio = 1.0;
    steerConfig.Feedback.RotorToSensorRatio = kSteerGearRatio;
    steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
    steerConfig.Slot0.kP = 40.0;
    steerConfig.Slot0.kD = 0.4;
    steerConfig.Slot0.kS = 0.25;
    reportConfig(turningCANId, m_turningMotor.getConfigurator().apply(steerConfig));

    m_canCoder.getAbsolutePosition().setUpdateFrequency(100);
    m_drivingMotor.getPosition().setUpdateFrequency(50);
    m_drivingMotor.getVelocity().setUpdateFrequency(50);
    m_drivingMotor.optimizeBusUtilization();
    stop();
  }

  /** Starts a fresh attempt to steer to the commanded angle. */
  public void beginSteer() {
    m_steerHealthy = true;
    m_watchArmed = true;
    m_steerFlipped = false;
    m_watchStart = Double.NaN;
  }

  /** Test mode only: briefly drives the steer motor so the wiring can be measured. */
  public void pulseSteer(double volts) {
    m_drivingMotor.setControl(m_neutral);
    m_turningMotor.setControl(m_probeVoltage.withOutput(volts));
  }

  public void stop() {
    m_drivingMotor.setControl(m_neutral);
    m_turningMotor.setControl(m_neutral);
  }

  public int getCanCoderId() {
    return m_canCoder.getDeviceID();
  }

  public int getTurningCanId() {
    return m_turningMotor.getDeviceID();
  }

  public boolean isSteerHealthy() {
    return m_steerHealthy;
  }

  /** True if the CANcoder counts clockwise, so module angles must be negated. */
  public void setAngleMirrored(boolean mirrored) {
    m_angleMirrored = mirrored;
  }

  public boolean isAngleMirrored() {
    return m_angleMirrored;
  }

  /** Reverses only the drive roller direction, not where the wheel points. */
  public void setDriveInverted(boolean inverted) {
    m_driveInverted = inverted;
  }

  public boolean isDriveInverted() {
    return m_driveInverted;
  }

  public double getTargetDegrees() {
    return m_lastTargetDegrees;
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(getDriveVelocityMetersPerSecond(), getModuleAngle());
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        m_drivingMotor.getPosition().getValueAsDouble() * kWheelCircumferenceMeters, getModuleAngle());
  }

  public void setDesiredState(SwerveModuleState desiredState) {
    if (!m_steerHealthy || !isCanCoderOk()) {
      stop();
      return;
    }
    Rotation2d currentAngle = getModuleAngle();
    desiredState.optimize(currentAngle);
    // Scale by alignment so a wheel still turning never pushes the robot the wrong way.
    desiredState.speedMetersPerSecond *= Math.max(0.0, desiredState.angle.minus(currentAngle).getCos());
    if (Math.abs(desiredState.speedMetersPerSecond) < 0.05) {
      m_drivingMotor.setControl(m_neutral);
    } else {
      double wheelRps = desiredState.speedMetersPerSecond / kWheelCircumferenceMeters;
      if (m_driveInverted) {
        wheelRps = -wheelRps;
      }
      m_drivingMotor.setControl(m_driveRequest.withVelocity(wheelRps));
    }
    commandSteer(desiredState.angle, false);
  }

  /** Points the wheel at an absolute chassis angle. Drive roller stays stopped. */
  public void setWheelAngle(Rotation2d angle) {
    m_drivingMotor.setControl(m_neutral);
    commandSteer(angle, true);
  }

  public boolean isDrivingOk() {
    return m_drivingMotor.getPosition().refresh(false).getStatus().isOK();
  }

  public boolean isTurningOk() {
    return m_steerHealthy && m_turningMotor.isConnected();
  }

  public boolean isCanCoderOk() {
    return m_canCoder.getAbsolutePosition().refresh(false).getStatus().isOK();
  }

  /** Saves the wheel's current direction as chassis forward. Point the wheel forward first. */
  public void captureZero() {
    m_zeroOffset = getSensorRotations();
    Preferences.setDouble(m_zeroKey, m_zeroOffset);
  }

  public double getAngleDegrees() {
    return MathUtil.inputModulus(getModuleAngle().getDegrees(), -180.0, 180.0);
  }

  private void commandSteer(Rotation2d moduleAngle, boolean correctDirection) {
    if (!isCanCoderOk() || !m_steerHealthy) {
      m_turningMotor.setControl(m_neutral);
      return;
    }
    double target = toSensorRotations(moduleAngle);
    m_lastTargetDegrees = MathUtil.inputModulus(moduleAngle.getDegrees(), -180.0, 180.0);
    double error = MathUtil.inputModulus(target - getSensorRotations(), -0.5, 0.5);
    if (correctDirection && !correctDirection(error)) {
      return;
    }
    m_turningMotor.setControl(m_steerRequest.withPosition(target));
  }

  /**
   * Flips the motor once if the wheel moves away from the target. Stops the motor if the
   * CANcoder still does not follow, instead of letting that wheel spin.
   */
  private boolean correctDirection(double error) {
    if (!m_watchArmed) {
      return true;
    }
    double now = Timer.getFPGATimestamp();
    if (Double.isNaN(m_watchStart)) {
      m_watchStart = now;
      m_watchError = Math.abs(error);
      return true;
    }
    double elapsed = now - m_watchStart;
    double change = Math.abs(error) - m_watchError;
    boolean settled = Math.abs(error) < kHoldDegrees / 360.0 && change < 4.0 / 360.0;
    if (elapsed > 0.4 && (settled || change < -(4.0 / 360.0))) {
      m_watchArmed = false;
      return true;
    }
    if (elapsed > 0.4 && change > kWrongWayDegrees / 360.0) {
      if (!m_steerFlipped) {
        flipSteerInvert();
        m_steerFlipped = true;
        m_watchStart = now;
        m_watchError = Math.abs(error);
        return true;
      }
      disableSteer("is not following CANcoder " + m_canCoder.getDeviceID());
      return false;
    }
    if (elapsed > 1.5 && Math.abs(error) > kHoldDegrees / 360.0 && Math.abs(change) < 4.0 / 360.0) {
      disableSteer("did not move CANcoder " + m_canCoder.getDeviceID());
      return false;
    }
    return true;
  }

  private void flipSteerInvert() {
    MotorOutputConfigs output = new MotorOutputConfigs();
    m_turningMotor.getConfigurator().refresh(output);
    output.NeutralMode = NeutralModeValue.Brake;
    output.Inverted = output.Inverted == InvertedValue.Clockwise_Positive
        ? InvertedValue.CounterClockwise_Positive
        : InvertedValue.Clockwise_Positive;
    m_turningMotor.getConfigurator().apply(output);
  }

  private void disableSteer(String reason) {
    m_steerHealthy = false;
    m_watchArmed = false;
    m_turningMotor.setControl(m_neutral);
    DriverStation.reportWarning("Steer TalonFX " + m_turningMotor.getDeviceID() + " " + reason, false);
  }

  private double toSensorRotations(Rotation2d moduleAngle) {
    double rotations = m_angleMirrored ? -moduleAngle.getRotations() : moduleAngle.getRotations();
    return MathUtil.inputModulus(rotations + m_zeroOffset, -0.5, 0.5);
  }

  private double getSensorRotations() {
    return m_canCoder.getAbsolutePosition().refresh(false).getValueAsDouble();
  }

  private Rotation2d getModuleAngle() {
    double rotations = MathUtil.inputModulus(getSensorRotations() - m_zeroOffset, -0.5, 0.5);
    return Rotation2d.fromRotations(m_angleMirrored ? -rotations : rotations);
  }

  private double getDriveVelocityMetersPerSecond() {
    return m_drivingMotor.getVelocity().getValueAsDouble() * kWheelCircumferenceMeters;
  }

  private static void reportConfig(int canId, com.ctre.phoenix6.StatusCode status) {
    if (!status.isOK()) {
      DriverStation.reportError("TalonFX " + canId + " config failed: " + status, false);
    }
  }
}