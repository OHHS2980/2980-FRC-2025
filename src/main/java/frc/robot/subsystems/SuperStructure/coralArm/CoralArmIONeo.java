package frc.robot.subsystems.SuperStructure.coralArm;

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
import org.littletonrobotics.junction.AutoLogOutput;

public class CoralArmIONeo implements CoralArmIO {
  SparkMax armMotor;
  RelativeEncoder armEncoder;

  DutyCycleEncoder encoder;

  ArmFeedforward ffModel = new ArmFeedforward(0, 0, 0, 0);
  PIDController pidController = new PIDController(0, 0, 0);
  Rotation2d offset = Rotation2d.fromRadians(0.0);

  Rotation2d motorOffset;

  public CoralArmIONeo() {
    armMotor = new SparkMax(51, MotorType.kBrushless);

    armMotor.configure(
        new SparkMaxConfig().inverted(true),
        SparkBase.ResetMode.kResetSafeParameters,
        SparkBase.PersistMode.kPersistParameters);

    armEncoder = armMotor.getEncoder();
    armEncoder.setPosition(0.0);

    encoder = new DutyCycleEncoder(8);

    motorOffset = Rotation2d.fromRadians(getRadians());
  }

  @Override
  public void updateInputs(CoralArmIOInputs inputs) {
    inputs.absoluteEncoderConnected = encoder.isConnected();
    inputs.armPositionRad = getRadians();
    inputs.armVelocityRadPerSec =
        Units.rotationsPerMinuteToRadiansPerSecond(armEncoder.getVelocity());

    inputs.motorAppliedVolts = armMotor.getAppliedOutput();
    inputs.motorCurrentAmps = armMotor.getOutputCurrent();

    inputs.motorTempC = armMotor.getMotorTemperature();
  }

  @Override
  public void setVoltage(double voltage) {
    armMotor.setVoltage(voltage);
  }

  @Override
  public void setSetpoint(double positionRads, double velocityRadPerSec) {
    armMotor.setVoltage(
        pidController.calculate(getRadians(), positionRads)
            - 0.15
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
    return Units.rotationsToRadians(armEncoder.getPosition() / 54.6) - offset.getRadians();
  }

  @AutoLogOutput
  private double getDegrees() {
    return Units.rotationsToDegrees(armEncoder.getPosition() / 54.6) - offset.getDegrees();
  }
}
