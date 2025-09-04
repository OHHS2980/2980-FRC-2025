package frc.robot.subsystems.algae;

import org.littletonrobotics.junction.AutoLog;

public interface AlgaeIO {
  @AutoLog
  class AlgaeIOInputs {
    public boolean motorConnected = false;
    public double voltage = 0.0;
    public double current = 0.0;
    public double position = 0.0;
    public double veloctiy = 0.0;
    public double tempC = 0.0;
  }

  public default void updateInputs(AlgaeIOInputs inputs) {}

  public default void setVoltage(double voltage) {}
}
