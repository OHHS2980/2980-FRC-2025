package frc.robot.subsystems.SuperStructure.elevator;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Elevator extends SubsystemBase {

  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private final TrapezoidProfile profile = new TrapezoidProfile(new Constraints(0.5, 1));
  private boolean autoMove = false;
  private State goalState = new State(0, 0);

  public Elevator(ElevatorIO io) {
    this.io = io;
    switch (Constants.getMode()) {
      case REAL:
      case REPLAY:
        io.configurePID(13.0, 0.5, 0.5, 0, 0, 0.75, 0.5);
        break;
      case SIM:
        io.configurePID(700, 0, 0, 4, 0, 0.3, 0);
      default:
        break;
    }
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);

    if (autoMove) {
      State interState =
          profile.calculate(
              Constants.loopPeriodSecs, new State(inputs.position, inputs.veloctiy), goalState);

      io.setReference(goalState.position, goalState.velocity);
    }

    Logger.recordOutput(
        "Mechanism Positions/Elevator", new Pose3d(0, 0, inputs.position, new Rotation3d()));
  }

  public void setVoltage(double voltage, boolean safe) {
    autoMove = false;
    if (safe) {
      io.setVoltage(0);
    } else {
      io.setVoltage(voltage);
    }
  }

  public void stop() {
    io.stop();
  }

  public void setReference(double height, double velocity) {
    autoMove = true;
    goalState = new State(height, velocity);
  }

  @AutoLogOutput
  public double getElevatorPosition() {
    return inputs.position;
  }

  @AutoLogOutput
  public double getGoalPosition() {
    return goalState.position;
  }
}
