package frc.robot.subsystems.SuperStructure.groundCoralArm;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DutyCycleEncoder;

public class GroundCoralArmIONeo implements GroundCoralArmIO {
  SparkMax leftArmMotor, rightArmMotor;
  RelativeEncoder armEncoder;

  DutyCycleEncoder encoder;

  ArmFeedforward ffModel = new ArmFeedforward(0, 0, 0, 0);
  PIDController pidController = new PIDController(0, 0, 0);
  Rotation2d offset = Rotation2d.fromDegrees(64);

  Rotation2d motorOffset;

  public GroundCoralArmIONeo() {
    leftArmMotor = new SparkMax(25, MotorType.kBrushless);
    rightArmMotor = new SparkMax(26, MotorType.kBrushless);

    leftArmMotor.configure(
        new SparkMaxConfig().inverted(true),
        SparkBase.ResetMode.kResetSafeParameters,
        SparkBase.PersistMode.kPersistParameters);

    rightArmMotor.configure(
        new SparkMaxConfig().inverted(true),
        SparkBase.ResetMode.kResetSafeParameters,
        SparkBase.PersistMode.kPersistParameters);

    encoder = new DutyCycleEncoder(7);

    armEncoder = leftArmMotor.getEncoder();

    motorOffset = Rotation2d.fromRadians(getRadians());
  }

  @Override
  public void updateInputs(GroundCoralArmIOInputs inputs) {
    inputs.absoluteEncoderConnected = encoder.isConnected();
    inputs.armPositionRad = getRadians();
  }

  @Override
  public void setVoltage(double voltage) {
    leftArmMotor.setVoltage(-voltage);
    rightArmMotor.setVoltage(voltage);
  }

  @Override
  public void setSetpoint(double positionRads, double velocityRadPerSec) {
    setVoltage(
        pidController.calculate(getRadians() - motorOffset.getRadians(), positionRads)
            + ffModel.calculate(getRadians(), velocityRadPerSec));
  }

  @Override
  public void configurePID(
      double kP, double kI, double kD, double kV, double kA, double kG, double kS) {
    pidController.setP(kP);
    pidController.setI(kI);
    pidController.setD(kD);
    ffModel = new ArmFeedforward(kS, kG, kV, kA);
  }

  private double getRadians() {
    return Units.rotationsToRadians(armEncoder.getPosition() / (88.0 / 3.0)) - offset.getRadians();
  }
}
