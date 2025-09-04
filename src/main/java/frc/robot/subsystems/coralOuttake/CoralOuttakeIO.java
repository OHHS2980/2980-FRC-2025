package frc.robot.subsystems.coralOuttake;

import org.littletonrobotics.junction.AutoLog;

public interface CoralOuttakeIO {
  @AutoLog
  class CoralOuttakeIOInputs {
    public boolean motorConnected = false;

    public double outtakeVoltage = 0.0;
    public double outtakeCurrent = 0.0;
    public double outtakePosition = 0.0;
    public double outtakeVeloctiy = 0.0;
    public double outtakeTempC = 0.0;
  }

  public default void updateInputs(CoralOuttakeIOInputs inputs) {}

  public default void setVoltage(double voltage) {}
}
