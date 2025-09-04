package frc.robot.subsystems.groundAlgaeArm;

import static frc.robot.util.PoseUtils.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class GroundAlgaeArm extends SubsystemBase {
  private GroundAlgaeArmIO io;
  private final GroundAlgaeArmIOInputsAutoLogged inputs = new GroundAlgaeArmIOInputsAutoLogged();

  public GroundAlgaeArm(GroundAlgaeArmIO io) {
    this.io = io;

    // Switch constants based on mode (the physics simulator is treated as a
    // separate robot with different tuning)
    switch (Constants.getMode()) {
      case REAL:
      case REPLAY:
        io.configurePID(2, 0, 0.5, 0, 0, 0, 0);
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
    Logger.processInputs("Ground Algae Arm", inputs);

    Pose3d armOrigin = new Pose3d();
    Logger.recordOutput(
        "Ground Algae Arm/Arm Pose",
        rotationToRobotRelative(armOrigin, new Rotation3d(0, inputs.armPositionRad, 0)));
  }

  /** Run open loop at specified voltage */
  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }
}
