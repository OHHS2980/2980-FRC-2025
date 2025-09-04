// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.Mode;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.DriveTuning;
import frc.robot.subsystems.SuperStructure.Superstructure;
import frc.robot.subsystems.SuperStructure.Superstructure.ScoringGoal;
import frc.robot.subsystems.SuperStructure.coralArm.CoralArm;
import frc.robot.subsystems.SuperStructure.coralArm.CoralArmIO;
import frc.robot.subsystems.SuperStructure.coralArm.CoralArmIONeo;
import frc.robot.subsystems.SuperStructure.coralArm.CoralArmIOSim;
import frc.robot.subsystems.SuperStructure.elevator.Elevator;
import frc.robot.subsystems.SuperStructure.elevator.ElevatorIO;
import frc.robot.subsystems.SuperStructure.elevator.ElevatorIONeo;
import frc.robot.subsystems.SuperStructure.elevator.ElevatorIOSim;
import frc.robot.subsystems.coralOuttake.CoralOuttake;
import frc.robot.subsystems.coralOuttake.CoralOuttakeIO;
import frc.robot.subsystems.coralOuttake.CoralOuttakeIONeo;
import frc.robot.subsystems.coralOuttake.CoralOuttakeIOSim;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIONavX;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.module.ModuleIO;
import frc.robot.subsystems.drive.module.ModuleIOComp;
import frc.robot.subsystems.drive.module.ModuleIOMaple;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import java.io.IOException;
import java.util.List;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  Drive drive;
  Vision vision;
  Elevator elevator;
  CoralArm coralArm;
  CoralOuttake coralOuttake;
  Superstructure superstructure;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);
  private final CommandXboxController coDriver = new CommandXboxController(1);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    setupSubsystems();

    NamedCommands.registerCommand(
        "Set L1", Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L1)));
    NamedCommands.registerCommand(
        "Set L2", Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L2)));
    NamedCommands.registerCommand(
        "Set L3", Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L3)));
    NamedCommands.registerCommand(
        "Set L4", Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L4)));

    NamedCommands.registerCommand(
        "Set Left", Commands.runOnce(() -> superstructure.setScoringLeft(true)));
    NamedCommands.registerCommand(
        "Set Right", Commands.runOnce(() -> superstructure.setScoringLeft(false)));

    NamedCommands.registerCommand("Score Prep", superstructure.scorePrep());
    NamedCommands.registerCommand("Score Coral", superstructure.scoreCoral());

    NamedCommands.registerCommand("Intake Prep", superstructure.intakePrep());
    NamedCommands.registerCommand(
        "Intake", Commands.parallel(superstructure.intake(), coralOuttake.intake()));

    NamedCommands.registerCommand("Outtake", coralOuttake.outtake());

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Chooser");

    autoChooser.addOption("Left 1 L4", new PathPlannerAuto("Left1"));
    autoChooser.addOption("Center 1 L4", new PathPlannerAuto("Center1"));
    autoChooser.addOption("Right 1 L4", new PathPlannerAuto("Left1", true));

    autoChooser.addOption("Spinng", DriveTuning.spinny(drive));

    autoChooser.addOption(
        "Basic Center",
        Commands.sequence(
            Commands.runOnce(
                () ->
                    RobotState.getInstance()
                        .setPose(new Pose2d(7.588, 3.856, Rotation2d.fromDegrees(90)))),
            Commands.parallel(
                Commands.sequence(
                    DriveCommands.joystickDrive(drive, () -> -0.5, () -> 0.0, () -> 0.0)
                        .repeatedly()
                        .withDeadline(Commands.waitSeconds(5)),
                    DriveCommands.joystickDrive(drive, () -> 0.0, () -> 0.0, () -> 0.0),
                    Commands.waitSeconds(1)),
                superstructure.scorePrep()),
            superstructure.scoreCoral(),
            Commands.waitSeconds(1),
            coralOuttake.outtake(),
            DriveCommands.joystickDrive(drive, () -> 0.5, () -> 0.0, () -> 0.0)
                .repeatedly()
                .withDeadline(Commands.waitSeconds(1)),
            DriveCommands.joystickDrive(drive, () -> 0.0, () -> 0.0, () -> 0.0),
            superstructure.intakePrep(),
            coralOuttake.stop()));

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void setupSubsystems() {
    if (Constants.getMode() != Mode.REPLAY) {
      switch (Constants.getRobot()) {
        case COMPBOT:
          elevator = new Elevator(new ElevatorIONeo());
          // disabled cause no vis sys
          /*vision =
          new Vision(
              new VisionIOPhotonVision(
                  VisionConstants.camera0Name, VisionConstants.robotToCamera0),
              new VisionIOPhotonVision(
                  VisionConstants.camera1Name, VisionConstants.robotToCamera1));*/
          coralArm = new CoralArm(new CoralArmIONeo());
          coralOuttake = new CoralOuttake(new CoralOuttakeIONeo());
          coralArm.setElevatorPosition(() -> elevator.getElevatorPosition());
          drive =
              new Drive(
                  new GyroIONavX(),
                  new ModuleIOComp(0),
                  new ModuleIOComp(1),
                  new ModuleIOComp(2),
                  new ModuleIOComp(3));
          break;

        case SIMBOT:
          drive =
              new Drive(
                  new GyroIOSim(SimulationVisualizer.getInstance().getGyroSimulation()),
                  new ModuleIOMaple(
                      SimulationVisualizer.getInstance().getSwerveModuleSimulation(0)),
                  new ModuleIOMaple(
                      SimulationVisualizer.getInstance().getSwerveModuleSimulation(1)),
                  new ModuleIOMaple(
                      SimulationVisualizer.getInstance().getSwerveModuleSimulation(2)),
                  new ModuleIOMaple(
                      SimulationVisualizer.getInstance().getSwerveModuleSimulation(3)));
          /*vision =
          new Vision(
              new VisionIOPhotonVisionSim(
                  VisionConstants.camera0Name, VisionConstants.robotToCamera0),
              new VisionIOPhotonVisionSim(
                  VisionConstants.camera1Name, VisionConstants.robotToCamera1));*/
          elevator = new Elevator(new ElevatorIOSim());
          coralArm = new CoralArm(new CoralArmIOSim());
          coralArm.setElevatorPosition(() -> elevator.getElevatorPosition());
          coralOuttake = new CoralOuttake(new CoralOuttakeIOSim());
          break;

        default:
          break;
      }
    }

    // No-op implementations for replay
    if (drive == null) {
      drive =
          new Drive(
              new GyroIO() {},
              new ModuleIO() {},
              new ModuleIO() {},
              new ModuleIO() {},
              new ModuleIO() {});
    }

    if (vision == null) {
      vision = new Vision(new VisionIO() {});
    }

    if (elevator == null) {
      elevator = new Elevator(new ElevatorIO() {});
    }

    if (coralArm == null) {
      coralArm = new CoralArm(new CoralArmIO() {});
    }

    if (coralOuttake == null) {
      coralOuttake = new CoralOuttake(new CoralOuttakeIO() {});
    }

    superstructure = new Superstructure(elevator, coralArm);
  }

  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Reset gyro to 0 when B button is pressed
    /*controller
    .a()
    .onTrue(
        Commands.runOnce(
                () ->
                    RobotState.getInstance()
                        .setPose(
                            new Pose2d(
                                RobotState.getInstance().getEstimatedPose2d().getTranslation(),
                                DriverStation.getAlliance().get() // == Alliance.Red
                                    ? Rotation2d.fromDegrees(0)
                                    : Rotation2d.fromDegrees(180))))
            .ignoringDisable(true));*/

    coDriver.y().onTrue(Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L4)));
    coDriver.b().onTrue(Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L3)));
    coDriver.a().onTrue(Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L2)));
    coDriver.x().onTrue(Commands.runOnce(() -> superstructure.setCoralTarget(ScoringGoal.L1)));

    coDriver.rightBumper().onTrue(Commands.runOnce(() -> superstructure.setScoringLeft(false)));
    coDriver.leftBumper().onTrue(Commands.runOnce(() -> superstructure.setScoringLeft(true)));

    coDriver.start().onTrue(superstructure.defenseMode());

    controller.y().onTrue(superstructure.scorePrep());

    controller.x().onTrue(superstructure.intakePrep());

    controller.b().onTrue(superstructure.scoreCoral()).onFalse(superstructure.scorePrep());

    // controller.a().onTrue(superstructure.intake());

    controller
        .leftTrigger()
        .onTrue(Commands.parallel(superstructure.intake(), coralOuttake.intake()))
        .onFalse(Commands.parallel(superstructure.intakePrep(), coralOuttake.stop()));

    controller.rightTrigger().onTrue(coralOuttake.outtake()).onFalse(coralOuttake.stop());

    controller
        .povRight()
        .whileTrue(coralArm.setTargetPositionCommand(Rotation2d.fromDegrees(90)))
        .whileFalse(coralArm.setTargetPositionCommand(Rotation2d.fromDegrees(0.0)));
    controller
        .povLeft()
        .whileTrue(coralArm.setTargetPositionCommand(Rotation2d.fromDegrees(-90)))
        .whileFalse(coralArm.setTargetPositionCommand(Rotation2d.fromDegrees(0.0)));
  }

  public Command getAutoCommand() {
    return autoChooser.get();
  }

  private Pose2d[] getPathPose2ds() {
    try {
      List<Pose2d> list = PathPlannerPath.fromPathFile("Example Path").getPathPoses();
      Pose2d[] result = new Pose2d[list.size()];
      for (int i = 0; i < result.length; i++) {
        result[i] = list.get(i);
      }
      return result;
    } catch (FileVersionException e) {
      e.printStackTrace();
    } catch (IOException e) {
      e.printStackTrace();
    } catch (ParseException e) {
      e.printStackTrace();
    } finally {

    }
    return null;
  }

  private void addTuningAutos() {
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        Commands.sequence(
            Commands.runOnce(
                () ->
                    SimulationVisualizer.getInstance()
                        .setPositiion(new Pose2d(0, -1.5, new Rotation2d()))),
            drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward)));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        Commands.sequence(
            Commands.runOnce(
                () ->
                    SimulationVisualizer.getInstance()
                        .setPositiion(new Pose2d(0, -1.5, new Rotation2d()))),
            drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse)));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)",
        Commands.sequence(
            Commands.runOnce(
                () ->
                    SimulationVisualizer.getInstance()
                        .setPositiion(new Pose2d(0, -1.5, new Rotation2d()))),
            drive.sysIdDynamic(SysIdRoutine.Direction.kForward)));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)",
        Commands.sequence(
            Commands.runOnce(
                () ->
                    SimulationVisualizer.getInstance()
                        .setPositiion(new Pose2d(0, -1.5, new Rotation2d()))),
            drive.sysIdDynamic(SysIdRoutine.Direction.kReverse)));

    PathPlannerAuto testingAuto = new PathPlannerAuto("New Auto");
    autoChooser.addOption("Pathplanner Test", testingAuto);
  }
}
