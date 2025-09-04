package frc.robot.subsystems.coralOuttake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class CoralOuttake extends SubsystemBase {
  private final CoralOuttakeIO io;
  private final CoralOuttakeIOInputsAutoLogged inputs = new CoralOuttakeIOInputsAutoLogged();

  /** Creates a new Coral Funnel. */
  public CoralOuttake(CoralOuttakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Coral Outtake", inputs);
  }

  public Command outtake() {
    return Commands.run(() -> io.setVoltage(1), this);
  }

  public Command stop() {
    return Commands.runOnce(() -> io.setVoltage(0), this);
  }

  public Command intake() {
    return Commands.runOnce(() -> io.setVoltage(-7), this);
  }
}
