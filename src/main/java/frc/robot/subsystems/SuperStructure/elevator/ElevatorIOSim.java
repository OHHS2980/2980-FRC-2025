package frc.robot.subsystems.SuperStructure.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.Constants;

public class ElevatorIOSim implements ElevatorIO {

  private ElevatorSim sim =
      new ElevatorSim(
          DCMotor.getNEO(2),
          10,
          10,
          Units.inchesToMeters(0.5),
          0,
          Units.inchesToMeters(30),
          true,
          0);
  private PIDController pid = new PIDController(0, 0, 0);
  private ElevatorFeedforward ffModel = new ElevatorFeedforward(0, 0, 0);

  double goalPosition = 0.0;
  double goalVelocity = 0.0;

  boolean closedLoop = false;
  double appliedVoltage = 0.0;

  public ElevatorIOSim() {}

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    if (closedLoop) {
      appliedVoltage =
          pid.calculate(sim.getPositionMeters(), goalPosition) + ffModel.calculate(goalVelocity);
    }
    MathUtil.clamp(appliedVoltage, -12, 12);
    sim.setInputVoltage(appliedVoltage);
    sim.update(Constants.loopPeriodSecs);

    inputs.motorConnected = true;
    inputs.voltage = appliedVoltage;
    inputs.current = sim.getCurrentDrawAmps();
    inputs.position = sim.getPositionMeters();
    inputs.veloctiy = sim.getVelocityMetersPerSecond();
  }

  @Override
  public void setVoltage(double voltage) {
    closedLoop = false;
    appliedVoltage = voltage;
  }

  @Override
  public void setReference(double position, double velocity) {
    closedLoop = true;
    goalPosition = position;
    goalVelocity = velocity;
  }

  @Override
  public void configurePID(
      double kP, double kI, double kD, double kV, double kA, double kG, double kS) {
    pid.setP(kP);
    pid.setI(kI);
    pid.setD(kD);
    ffModel = new ElevatorFeedforward(kS, kG, kV);
  }
}
