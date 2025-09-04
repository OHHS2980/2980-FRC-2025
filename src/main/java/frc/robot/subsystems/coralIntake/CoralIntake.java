package frc.robot.subsystems.coralIntake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class CoralIntake extends SubsystemBase {
  private final CoralIntakeIO io;
  private final CoralIntakeIOInputsAutoLogged inputs = new CoralIntakeIOInputsAutoLogged();

  /** Creates a new Coral Funnel. */
  public CoralIntake(CoralIntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Coral Intake", inputs);
  }

  public Command intake() {
    return Commands.run(
        () -> {
          io.setAlginVoltage(12);
          io.setIntakeVoltage(10);
        },
        this);
  }

  public Command stop() {
    return Commands.runOnce(
        () -> {
          io.setAlginVoltage(0);
          io.setIntakeVoltage(0);
        },
        this);
  }

  public Command outtake() {
    return Commands.run(
        () -> {
          io.setAlginVoltage(0);
          io.setIntakeVoltage(-10);
        },
        this);
  }
}
