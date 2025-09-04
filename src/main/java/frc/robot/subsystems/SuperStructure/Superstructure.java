package frc.robot.subsystems.SuperStructure;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.SuperStructure.coralArm.CoralArm;
import frc.robot.subsystems.SuperStructure.elevator.Elevator;
import frc.robot.util.EqualsUtil;
import lombok.RequiredArgsConstructor;
import org.littletonrobotics.junction.AutoLogOutput;

public class Superstructure {
  Elevator elevator;
  CoralArm coralArm;

  @AutoLogOutput private boolean scoringLeft = true;

  @RequiredArgsConstructor
  public enum ScoringGoal {
    L1(0.0, 58),
    L2(0.0, 76),
    L3(0.1, 130),
    L4(0.74, 127);
    private final double elevatorSetpoint;
    private final double armSetpoint;

    private double getHeight() {
      return elevatorSetpoint;
    }

    private double getArm() {
      return armSetpoint;
    }
  }

  private ScoringGoal coralTarget = ScoringGoal.L4;

  public Superstructure(Elevator elevator, CoralArm coralArm) {
    this.elevator = elevator;
    this.coralArm = coralArm;
  }

  public Command intakePrep() {
    return Commands.parallel(
        Commands.runOnce(() -> elevator.setReference(Units.inchesToMeters(8), 0), elevator),
        Commands.sequence(
            Commands.waitUntil(() -> elevator.getElevatorPosition() > Units.inchesToMeters(7.5)),
            coralArm.setTargetPositionCommand(Rotation2d.fromDegrees(0.0))));
  }

  public Command defenseMode() {
    return Commands.sequence(
        intakePrep(),
        Commands.waitUntil(
            () ->
                EqualsUtil.epsilonEquals(
                    0.0, Math.abs(coralArm.getRotation2d().getDegrees()), 2.5)),
        Commands.runOnce(() -> elevator.setReference(0, 0), elevator));
  }

  public Command intake() {
    return Commands.sequence(
        intakePrep(),
        Commands.waitUntil(
            () ->
                EqualsUtil.epsilonEquals(0.0, Math.abs(coralArm.getRotation2d().getDegrees()), 13)),
        Commands.runOnce(() -> elevator.setReference(0.04, 0), elevator));
  }

  public Command scorePrep() {
    return Commands.sequence(
        Commands.runOnce(
            () ->
                elevator.setReference(
                    Math.max(Units.inchesToMeters(9), coralTarget.elevatorSetpoint), 0),
            elevator),
        Commands.waitUntil(() -> elevator.getElevatorPosition() > Units.inchesToMeters(8)),
        Commands.runOnce(() -> coralArm.setTarget(getRotationGoal()), coralArm),
        Commands.waitUntil(
            () ->
                EqualsUtil.epsilonEquals(
                    coralArm.getRotation2d().getDegrees(), 60 * (scoringLeft ? 1 : -1), 13)),
        Commands.runOnce(() -> elevator.setReference(coralTarget.getHeight(), 0), elevator));
  }

  public Command scoreCoral() {
    return Commands.runOnce(
        () -> coralArm.setTarget(Rotation2d.fromDegrees(85 * (scoringLeft ? 1 : -1))), coralArm);
  }

  public void setCoralTarget(ScoringGoal goal) {
    coralTarget = goal;
  }

  public void setScoringLeft(boolean side) {
    scoringLeft = side;
  }

  @AutoLogOutput
  private double getArmPosition() {
    return coralTarget.getArm() * (scoringLeft ? 1 : -1);
  }

  @AutoLogOutput
  private Rotation2d getRotationGoal() {
    return Rotation2d.fromDegrees(getArmPosition());
  }
}
