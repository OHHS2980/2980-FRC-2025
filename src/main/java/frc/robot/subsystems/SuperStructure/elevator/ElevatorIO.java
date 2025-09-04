package frc.robot.subsystems.SuperStructure.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  class ElevatorIOInputs {
    public boolean motorConnected = false;
    public double voltage = 0.0;
    public double current = 0.0;
    public double position = 0.0;
    public double veloctiy = 0.0;
    public double tempC = 0.0;
    public boolean limitSwitch = false;
  }

  public default void updateInputs(ElevatorIOInputs inputs) {}

  public default void setVoltage(double voltage) {}

  public default void setReference(double position, double velocity) {}

  public default void stop() {}

  public default void configurePID(
      double kP, double kI, double kD, double kV, double kA, double kG, double kS) {}
}
