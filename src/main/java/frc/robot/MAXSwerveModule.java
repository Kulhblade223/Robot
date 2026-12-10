package frc.robot; // Change to "package frc.robot;" if placed directly in frc/robot

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;

public class MAXSwerveModule {
  private final SparkMax m_drivingSpark;
  private final SparkMax m_turningSpark;

  private final RelativeEncoder m_drivingEncoder;
  private final RelativeEncoder m_turningMotorEncoder;
  private final CANcoder m_canCoder;

  private final SparkClosedLoopController m_drivingClosedLoopController;
  private final SparkClosedLoopController m_turningClosedLoopController;

  private double m_chassisAngularOffset = 0;
  private SwerveModuleState m_desiredState = new SwerveModuleState(0.0, new Rotation2d());

  // Physical constants (Update these if using SDS MK4/MK4i instead of REV MAXSwerve)
  private static final int kDrivingMotorPinionTeeth = 14;
  private static final double kWheelDiameterMeters = Units.inchesToMeters(3.0); // 4.0 for SDS MK4i
  private static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
  private static final double kDrivingMotorFreeSpeedRps = 5676.0 / 60.0;
  private static final double kDrivingMotorReduction = (45.0 * 22.0) / (kDrivingMotorPinionTeeth * 15.0);
  private static final double kDriveWheelFreeSpeedRps =
      (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters) / kDrivingMotorReduction;

  // Steering gear ratio: 9424.0 / 203.0 (~46.42:1) for MAXSwerve, or 150.0 / 7.0 (~21.43:1) for SDS MK4i
  private static final double kTurningMotorReduction = 9424.0 / 203.0;

  private static double normalizeRadians0To2Pi(double radians) {
    double wrapped = radians % (2.0 * Math.PI);
    return wrapped < 0.0 ? wrapped + (2.0 * Math.PI) : wrapped;
  }

  /**
   * Constructs a SwerveModule using REV SPARK MAX controllers and a CTRE CANcoder.
   */
  public MAXSwerveModule(
      int drivingCANId, int turningCANId, int cancoderCANId, double chassisAngularOffset) {
    m_drivingSpark = new SparkMax(drivingCANId, MotorType.kBrushless);
    m_turningSpark = new SparkMax(turningCANId, MotorType.kBrushless);
    m_canCoder = new CANcoder(cancoderCANId);

    m_drivingEncoder = m_drivingSpark.getEncoder();
    m_turningMotorEncoder = m_turningSpark.getEncoder();

    m_drivingClosedLoopController = m_drivingSpark.getClosedLoopController();
    m_turningClosedLoopController = m_turningSpark.getClosedLoopController();

    // 1. Configure Driving SPARK MAX
    SparkMaxConfig drivingConfig = new SparkMaxConfig();
    double drivingFactor = kWheelCircumferenceMeters / kDrivingMotorReduction;
    double drivingVelocityFeedForward = 1.0 / kDriveWheelFreeSpeedRps;

    drivingConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(50);
    drivingConfig.encoder
        .positionConversionFactor(drivingFactor) // meters
        .velocityConversionFactor(drivingFactor / 60.0); // meters per second
    drivingConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(0.04, 0, 0)
        .outputRange(-1, 1)
        .feedForward.kV(drivingVelocityFeedForward);

    m_drivingSpark.configure(
        drivingConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // 2. Configure Turning SPARK MAX (Using built-in motor encoder seeded by CANcoder)
    SparkMaxConfig turningConfig = new SparkMaxConfig();
    double turningFactor = (2.0 * Math.PI) / kTurningMotorReduction;

    turningConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(20);
    turningConfig.encoder
        .positionConversionFactor(turningFactor) // radians
        .velocityConversionFactor(turningFactor / 60.0); // radians per second
    turningConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(1.0, 0, 0)
        .outputRange(-1, 1)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(0, 2.0 * Math.PI);

    m_turningSpark.configure(
        turningConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    m_chassisAngularOffset = chassisAngularOffset;

    // Seed the SPARK MAX internal turning encoder with the CANcoder's absolute angle
    resetToAbsolute();

    m_desiredState.angle = getCanCoderAngle();
    m_drivingEncoder.setPosition(0);
  }

  /** Reads the absolute angle from the CTRE CANcoder in radians. */
  public Rotation2d getCanCoderAngle() {
    double rotations = m_canCoder.getAbsolutePosition().getValueAsDouble();
    return Rotation2d.fromRadians(normalizeRadians0To2Pi(Rotation2d.fromRotations(rotations).getRadians()));
  }

  /** Syncs the turning motor's internal encoder with the CANcoder. */
  public void resetToAbsolute() {
    m_turningMotorEncoder.setPosition(normalizeRadians0To2Pi(getCanCoderAngle().getRadians()));
  }

  /** Public startup sync hook for robot init / mode transitions. */
  public void syncTurningEncoderToAbsolute() {
    resetToAbsolute();
  }

  /** Returns the current state of the module. */
  public SwerveModuleState getState() {
    return new SwerveModuleState(
        m_drivingEncoder.getVelocity(),
        getCanCoderAngle().minus(Rotation2d.fromRadians(m_chassisAngularOffset)));
  }

  /** Returns the current position of the module. */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        m_drivingEncoder.getPosition(),
        getCanCoderAngle().minus(Rotation2d.fromRadians(m_chassisAngularOffset)));
  }

  /** Sets the desired state for the module. */
  public void setDesiredState(SwerveModuleState desiredState) {
    // Apply chassis angular offset to the desired state
    SwerveModuleState correctedDesiredState = new SwerveModuleState();
    correctedDesiredState.speedMetersPerSecond = desiredState.speedMetersPerSecond;
    correctedDesiredState.angle =
        desiredState.angle.plus(Rotation2d.fromRadians(m_chassisAngularOffset));

    // Optimize the reference state to avoid spinning further than 90 degrees
    Rotation2d currentAngle = getCanCoderAngle();
    correctedDesiredState.optimize(currentAngle);

    // Command driving and turning SPARK MAX controllers toward their setpoints
    m_drivingClosedLoopController.setReference(
        correctedDesiredState.speedMetersPerSecond, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
    m_turningClosedLoopController.setReference(
        correctedDesiredState.angle.getRadians(), ControlType.kPosition, ClosedLoopSlot.kSlot0);

    m_desiredState = desiredState;
  }

  /** Zeroes the driving encoder. */
  public void resetEncoders() {
    m_drivingEncoder.setPosition(0);
  }
}
