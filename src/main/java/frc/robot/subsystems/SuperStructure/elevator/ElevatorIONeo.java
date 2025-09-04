package frc.robot.subsystems.SuperStructure.elevator;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DigitalInput;
import org.littletonrobotics.junction.Logger;

public class ElevatorIONeo implements ElevatorIO {
  SparkMax motor;
  RelativeEncoder encoder;
  PIDController controller = new PIDController(0, 0, 0);
  ElevatorFeedforward ffModel = new ElevatorFeedforward(0, 0, 0);

  DigitalInput limitSwitch = new DigitalInput(0);

  public ElevatorIONeo() {
    motor = new SparkMax(20, MotorType.kBrushless);

    motor.configure(
        new SparkMaxConfig().inverted(false),
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    encoder = motor.getEncoder();
    controller.reset();
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.motorConnected = true;
    inputs.voltage = motor.getAppliedOutput();
    inputs.current = motor.getOutputCurrent();
    inputs.position = getHeight();
    inputs.veloctiy = encoder.getVelocity();
    inputs.tempC = motor.getMotorTemperature();
    inputs.limitSwitch = limitSwitch.get();

    if (!limitSwitch.get()) {
      encoder.setPosition(0);
    }
  }

  @Override
  public void setVoltage(double voltage) {
    motor.setVoltage(voltage);
  }

  @Override
  public void setReference(double position, double velocity) {
    Logger.recordOutput("Elevator PID", controller.calculate(getHeight(), position));
    Logger.recordOutput("Elevator FF", ffModel.calculate(velocity));
    Logger.recordOutput(
        "Elevator Total",
        controller.calculate(getHeight(), position) + ffModel.calculate(velocity));
    motor.setVoltage(controller.calculate(getHeight(), position) + ffModel.calculate(velocity));
  }

  @Override
  public void configurePID(
      double kP, double kI, double kD, double kV, double kA, double kG, double kS) {
    controller.setP(kP);
    controller.setI(kI);
    controller.setD(kD);

    ffModel = new ElevatorFeedforward(kS, kG, kV);
  }

  private double getHeight() {
    return encoder.getPosition() * 0.0179879518;
  }
}
