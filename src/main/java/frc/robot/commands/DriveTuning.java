package frc.robot.commands;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import org.littletonrobotics.junction.Logger;

public class DriveTuning {
  public static Command spinny(Drive drive) {
    return new Command() {
      double startingRotationRad = 0.0;
      double totalRotationRad = 0.0;
      double previousRotationRad = 0.0;

      @Override
      public void initialize() {
        startingRotationRad = drive.getGyroRadians();
        previousRotationRad = startingRotationRad;
        totalRotationRad = 0.0;
        // Start the joystick drive with 0.0 for x and y, and 0.3 for the rotation rate
        DriveCommands.joystickDrive(drive, () -> 0.0, () -> 0.0, () -> 0.3).schedule();
      }

      @Override
      public void execute() {
        double currentRotationRad = drive.getGyroRadians();

        // Calculate the difference between current and previous rotation
        double deltaRotationRad = currentRotationRad - previousRotationRad;

        // Handle angle wrapping between -π and π
        if (deltaRotationRad > Math.PI) {
          deltaRotationRad -= 2 * Math.PI; // Wrapped over the +π boundary
        } else if (deltaRotationRad < -Math.PI) {
          deltaRotationRad += 2 * Math.PI; // Wrapped over the -π boundary
        }

        // Update the total rotation
        totalRotationRad += deltaRotationRad;

        // Store the current rotation as previous for the next cycle
        previousRotationRad = currentRotationRad;

        Logger.recordOutput("Wheel Radius Test/Testing Rotations", getTotalRotation());
        Logger.recordOutput("Wheel Radius Test/Testing Drive Radians", drive.getDistanceRad());

        double circumference = DriveConstants.driveBaseRadius * 2 * Math.PI;

        // Calculate the total distance based on the wheel's circumference and total rotations
        double totalDistance = Units.radiansToRotations(getTotalRotation()) * circumference;

        // Calculate the wheel radius based on total distance traveled and rotations
        double wheelRadiusMeters = totalDistance / drive.getDistanceRad();

        Logger.recordOutput("Wheel Radius Test/Wheel Radius", wheelRadiusMeters);
      }

      @Override
      public boolean isFinished() {
        // End the command if the total rotation exceeds 10 full rotations (π * 10)
        return getTotalRotation() > Math.PI * 10;
      }

      @Override
      public void end(boolean interrupted) {}

      public double getTotalRotation() {
        return totalRotationRad;
      }
    };
  }
}
