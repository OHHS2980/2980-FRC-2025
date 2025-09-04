package frc.robot.subsystems.coralIntake;

import static frc.robot.util.SparkUtil.*;
import static frc.robot.util.SparkUtil.sparkStickyFault;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

public class CoralIntakeIONeo implements CoralIntakeIO {
  SparkMax intakeMotor;
  SparkMaxConfig intakeConfig;
  RelativeEncoder intakeEncoder;

  SparkMax alignMotor;
  SparkMaxConfig alignConfig;
  RelativeEncoder alignEncoder;

  public CoralIntakeIONeo() {
    intakeMotor = new SparkMax(30, MotorType.kBrushless);
    intakeConfig = new SparkMaxConfig();
    intakeMotor.configure(
        intakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    intakeEncoder = intakeMotor.getEncoder();

    alignMotor = new SparkMax(31, MotorType.kBrushless);
    alignConfig = new SparkMaxConfig();
    alignMotor.configure(
        alignConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    alignEncoder = alignMotor.getEncoder();
  }

  @Override
  public void updateInputs(CoralIntakeIOInputs inputs) {
    sparkStickyFault = false;

    ifOk(intakeMotor, () -> intakeMotor.getBusVoltage(), (value) -> inputs.intakeVoltage = value);
    ifOk(
        intakeMotor, () -> intakeMotor.getOutputCurrent(), (value) -> inputs.intakeVoltage = value);
    ifOk(intakeMotor, () -> intakeEncoder.getPosition(), (value) -> inputs.intakePosition = value);
    ifOk(intakeMotor, () -> intakeEncoder.getVelocity(), (value) -> inputs.intakeVeloctiy = value);
    ifOk(
        intakeMotor,
        () -> intakeMotor.getMotorTemperature(),
        (value) -> inputs.intakeTempC = value);

    inputs.intakeMotorConnected = sparkStickyFault;

    sparkStickyFault = false;

    ifOk(alignMotor, () -> alignMotor.getBusVoltage(), (value) -> inputs.alignVoltage = value);
    ifOk(alignMotor, () -> alignMotor.getOutputCurrent(), (value) -> inputs.alignVoltage = value);
    ifOk(alignMotor, () -> alignEncoder.getPosition(), (value) -> inputs.alignPosition = value);
    ifOk(alignMotor, () -> alignEncoder.getVelocity(), (value) -> inputs.alignVeloctiy = value);
    ifOk(alignMotor, () -> alignMotor.getMotorTemperature(), (value) -> inputs.alignTempC = value);

    inputs.alignMotorConnected = sparkStickyFault;
  }

  @Override
  public void setIntakeVoltage(double voltage) {
    intakeMotor.setVoltage(voltage);
  }

  @Override
  public void setAlginVoltage(double voltage) {
    alignMotor.setVoltage(voltage);
  }
}
