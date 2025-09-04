package frc.robot.subsystems.coralIntake;

import org.littletonrobotics.junction.AutoLog;

public interface CoralIntakeIO {
  @AutoLog
  class CoralIntakeIOInputs {
    public boolean intakeMotorConnected = false;
    public boolean alignMotorConnected = false;

    public double intakeVoltage = 0.0;
    public double intakeCurrent = 0.0;
    public double intakePosition = 0.0;
    public double intakeVeloctiy = 0.0;
    public double intakeTempC = 0.0;

    public double alignVoltage = 0.0;
    public double alignCurrent = 0.0;
    public double alignPosition = 0.0;
    public double alignVeloctiy = 0.0;
    public double alignTempC = 0.0;
  }

  public default void updateInputs(CoralIntakeIOInputs inputs) {}

  public default void setIntakeVoltage(double voltage) {}

  public default void setAlginVoltage(double voltage) {}
}
