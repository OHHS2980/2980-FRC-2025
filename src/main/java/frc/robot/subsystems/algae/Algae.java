package frc.robot.subsystems.algae;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Algae extends SubsystemBase {
  private final AlgaeIO io;
  private final AlgaeIOInputsAutoLogged inputs = new AlgaeIOInputsAutoLogged();

  /** Creates a new Algae. */
  public Algae(AlgaeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Algae", inputs);
  }

  /** Run open loop at the specified voltage. */
  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }

  public Command intake() {
    return Commands.runOnce(() -> setVoltage(0), this);
  }

  public Command outtake() {
    return Commands.runOnce(() -> setVoltage(6), this);
  }

  public Command stop() {
    return Commands.runOnce(() -> setVoltage(0), this);
  }
}
