package frc.robot.subsystems.SuperStructure.coralArm;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;
import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class CoralArm extends SubsystemBase {
  private CoralArmIO io;
  private final CoralArmIOInputsAutoLogged inputs = new CoralArmIOInputsAutoLogged();

  @Setter private DoubleSupplier elevatorPosition = () -> 0.0;

  @AutoLogOutput private boolean autoMove = false;
  @AutoLogOutput private Rotation2d goalPosition = new Rotation2d();

  public CoralArm(CoralArmIO io) {
    this.io = io;

    // Switch constants based on mode (the physics simulator is treated as a
    // separate robot with different tuning)
    switch (Constants.getMode()) {
      case REAL:
      case REPLAY:
        io.configurePID(3.5, 0.8, 0.6, 0, 0, 0.45, 0.5);
        break;
      case SIM:
        io.configurePID(0.5, 0, 0, 0, 0, 0, 0);
        break;
      default:
        break;
    }
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Coral Arm", inputs);

    if (autoMove) {
      io.setSetpoint(goalPosition.getRadians(), 0);
    }

    Pose3d armOrigin = new Pose3d(0.0, 0.0, 0.94, new Rotation3d());
    Logger.recordOutput(
        "Mechanism Positions/Coral Arm",
        new Pose3d(
            new Translation3d()
                .minus(armOrigin.getTranslation())
                .rotateBy(new Rotation3d(inputs.armPositionRad, 0, 0))
                .plus(armOrigin.getTranslation())
                .plus(new Translation3d(0, 0, elevatorPosition.getAsDouble())),
            new Rotation3d(inputs.armPositionRad, 0, 0)));
  }

  /** Run open loop at specified voltage */
  public void setVoltage(double voltage, boolean safe) {
    autoMove = false;
    io.setVoltage(voltage);
  }

  public void setTarget(Rotation2d goal) {
    autoMove = true;
    goalPosition = goal;
  }

  public Command setTargetPositionCommand(Rotation2d targetPosition) {
    return Commands.runOnce(() -> setTarget(targetPosition), this);
  }

  public Rotation2d getRotation2d() {
    return Rotation2d.fromRadians(inputs.armPositionRad);
  }
}
