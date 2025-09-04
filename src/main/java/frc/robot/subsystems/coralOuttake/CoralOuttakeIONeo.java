package frc.robot.subsystems.coralOuttake;

import static frc.robot.util.SparkUtil.*;
import static frc.robot.util.SparkUtil.sparkStickyFault;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

public class CoralOuttakeIONeo implements CoralOuttakeIO {
  SparkMax outtakeMotor;
  SparkMaxConfig outtakeConfig;
  RelativeEncoder encoder;

  public CoralOuttakeIONeo() {
    outtakeMotor = new SparkMax(55, MotorType.kBrushless);
    outtakeMotor.configure(
        new SparkMaxConfig().inverted(true),
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    encoder = outtakeMotor.getEncoder();
  }

  @Override
  public void updateInputs(CoralOuttakeIOInputs inputs) {
    sparkStickyFault = false;

    ifOk(
        outtakeMotor, () -> outtakeMotor.getBusVoltage(), (value) -> inputs.outtakeVoltage = value);
    ifOk(
        outtakeMotor,
        () -> outtakeMotor.getOutputCurrent(),
        (value) -> inputs.outtakeVoltage = value);
    ifOk(outtakeMotor, () -> encoder.getPosition(), (value) -> inputs.outtakePosition = value);
    ifOk(outtakeMotor, () -> encoder.getVelocity(), (value) -> inputs.outtakeVeloctiy = value);
    ifOk(
        outtakeMotor,
        () -> outtakeMotor.getMotorTemperature(),
        (value) -> inputs.outtakeTempC = value);

    inputs.motorConnected = sparkStickyFault;
  }

  @Override
  public void setVoltage(double voltage) {
    outtakeMotor.setVoltage(voltage);
  }
}
