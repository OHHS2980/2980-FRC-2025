package frc.robot.subsystems.SuperStructure.groundCoralArm;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class GroundCoralArm extends SubsystemBase {
  private GroundCoralArmIO io;
  private final GroundCoralArmIOInputsAutoLogged inputs = new GroundCoralArmIOInputsAutoLogged();

  @AutoLogOutput private boolean autoMove = false;
  private Rotation2d goalPosition = new Rotation2d();

  public GroundCoralArm(GroundCoralArmIO io) {
    this.io = io;

    // Switch constants based on mode (the physics simulator is treated as a
    // separate robot with different tuning)
    switch (Constants.getMode()) {
      case REAL:
      case REPLAY:
        io.configurePID(0.1, 0, 0.5, 0, 0, 0, 0);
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
    Logger.processInputs("Ground Intake Arm", inputs);

    if (autoMove) {
      io.setSetpoint(goalPosition.getRadians(), 0);
    }

    Pose3d armOrigin = new Pose3d(0.3, 0, 0.19, new Rotation3d());
    Logger.recordOutput(
        "Mechanism Positions/Ground Coral Arm",
        new Pose3d(
            new Translation3d()
                .minus(armOrigin.getTranslation())
                .rotateBy(new Rotation3d(0, inputs.armPositionRad - Math.PI * 0.75, 0))
                .plus(armOrigin.getTranslation()),
            new Rotation3d(0, inputs.armPositionRad - Math.PI * 0.75, 0)));
  }

  /** Run open loop at specified voltage */
  public void setVoltage(double voltage, boolean safe) {
    autoMove = false;
    io.setVoltage(voltage);
  }

  public void setTarget(Rotation2d target) {
    autoMove = true;
    goalPosition = target;
  }

  public Command setTargetPosition(Rotation2d targetPosition) {
    return Commands.run(() -> io.setSetpoint(targetPosition.getRadians(), 0.0), this);
  }
}
