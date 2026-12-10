package frc.robot;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * Swerve module using TalonFX drive and steer motors and a CANcoder.
 * CAN IDs 0-7 in the Driver Station log are not SPARK MAXes.
 */
public class MAXSwerveModule {
  private static final int kDrivingMotorPinionTeeth = 14;
  private static final double kWheelDiameterMeters = Units.inchesToMeters(3.0);
  private static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
  private static final double kDrivingMotorFreeSpeedRps = 6000.0 / 60.0;
  private static final double kDrivingMotorReduction = (45.0 * 22.0) / (kDrivingMotorPinionTeeth * 15.0);
  private static final double kTurningMotorReduction = 9424.0 / 203.0;

  private final TalonFX m_drivingMotor;
  private final TalonFX m_turningMotor;
  private final CANcoder m_canCoder;
  private final VelocityVoltage m_driveRequest = new VelocityVoltage(0).withSlot(0);
  private final PositionVoltage m_steerRequest = new PositionVoltage(0).withSlot(0);
  private double m_chassisAngularOffset;

  public MAXSwerveModule(
      int drivingCANId, int turningCANId, int cancoderCANId, double chassisAngularOffset) {
    m_drivingMotor = new TalonFX(drivingCANId);
    m_turningMotor = new TalonFX(turningCANId);
    m_canCoder = new CANcoder(cancoderCANId);
    m_chassisAngularOffset = chassisAngularOffset;

    TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimit = 40;
    driveConfig.Feedback.SensorToMechanismRatio = kDrivingMotorReduction;
    driveConfig.Slot0.kP = 0.2;
    driveConfig.Slot0.kV = 12.0 / (kDrivingMotorFreeSpeedRps / kDrivingMotorReduction);
    reportConfig(drivingCANId, m_drivingMotor.getConfigurator().apply(driveConfig));

    TalonFXConfiguration steerConfig = new TalonFXConfiguration();
    steerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    steerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    steerConfig.CurrentLimits.SupplyCurrentLimit = 30;
    steerConfig.Feedback.withRemoteCANcoder(m_canCoder);
    steerConfig.Feedback.RotorToSensorRatio = kTurningMotorReduction;
    steerConfig.Feedback.SensorToMechanismRatio = 1.0;
    steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
    steerConfig.Slot0.kP = 12.0;
    steerConfig.Slot0.kD = 0.1;
    reportConfig(turningCANId, m_turningMotor.getConfigurator().apply(steerConfig));

    m_drivingMotor.getPosition().setUpdateFrequency(50);
    m_drivingMotor.getVelocity().setUpdateFrequency(50);
    m_turningMotor.getPosition().setUpdateFrequency(50);
    m_canCoder.getAbsolutePosition().setUpdateFrequency(50);
    m_drivingMotor.optimizeBusUtilization();
    m_turningMotor.optimizeBusUtilization();
    m_canCoder.optimizeBusUtilization();
  }

  private static double normalizeRadians0To2Pi(double radians) {
    double wrapped = radians % (2.0 * Math.PI);
    return wrapped < 0.0 ? wrapped + (2.0 * Math.PI) : wrapped;
  }

  public Rotation2d getCanCoderAngle() {
    return Rotation2d.fromRotations(m_canCoder.getAbsolutePosition().getValueAsDouble());
  }

  public void resetToAbsolute() {
    // Steer closed loop is fused to the CANcoder, so the angle is already absolute.
  }

  public void syncTurningEncoderToAbsolute() {
    resetToAbsolute();
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(getDriveVelocityMetersPerSecond(), getModuleAngle());
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        m_drivingMotor.getPosition().getValueAsDouble() * kWheelCircumferenceMeters, getModuleAngle());
  }

  public void setDesiredState(SwerveModuleState desiredState) {
    if (Math.abs(desiredState.speedMetersPerSecond) < 0.05) {
      setWheelAngle(desiredState.angle);
      return;
    }
    Rotation2d currentAngle = getModuleAngle();
    desiredState.optimize(currentAngle);
    double wheelRps = desiredState.speedMetersPerSecond / kWheelCircumferenceMeters;
    m_drivingMotor.setControl(m_driveRequest.withVelocity(wheelRps));
    commandSteer(desiredState.angle);
  }

  /** Points the wheel at an absolute chassis angle without reversing direction. */
  public void setWheelAngle(Rotation2d angle) {
    m_drivingMotor.setControl(m_driveRequest.withVelocity(0));
    commandSteer(angle);
  }

  private void commandSteer(Rotation2d moduleAngle) {
    double steerRotations =
        moduleAngle.plus(Rotation2d.fromRadians(m_chassisAngularOffset)).getRotations();
    m_turningMotor.setControl(m_steerRequest.withPosition(steerRotations));
  }

  public void resetEncoders() {
    m_drivingMotor.setPosition(0);
  }

  public boolean isDrivingOk() {
    return m_drivingMotor.getPosition().refresh().getStatus().isOK();
  }

  public boolean isTurningOk() {
    return m_turningMotor.getPosition().refresh().getStatus().isOK();
  }

  public boolean isCanCoderOk() {
    return m_canCoder.getAbsolutePosition().refresh().getStatus().isOK();
  }

  public Rotation2d getTurningEncoderAngle() {
    return getModuleAngle();
  }

  private Rotation2d getModuleAngle() {
    double moduleRadians =
        Rotation2d.fromRotations(m_turningMotor.getPosition().getValueAsDouble()).getRadians()
            - m_chassisAngularOffset;
    return Rotation2d.fromRadians(normalizeRadians0To2Pi(moduleRadians));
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