package frc.robot.subsystems.coralIntake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

public class CoralIntakeIOSim implements CoralIntakeIO {
  DCMotor gearbox = DCMotor.getNeo550(1);

  private DCMotorSim sim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, 0.5, 25), gearbox);

  private double appliedVoltage = 0.0;

  public CoralIntakeIOSim() {}

  @Override
  public void updateInputs(CoralIntakeIOInputs inputs) {
    // Update sim
    appliedVoltage = MathUtil.clamp(appliedVoltage, -12, 12);

    sim.setInput(appliedVoltage);
    sim.update(Constants.loopPeriodSecs);
  }
}
