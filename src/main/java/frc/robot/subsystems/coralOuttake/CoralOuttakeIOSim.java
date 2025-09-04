package frc.robot.subsystems.coralOuttake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

public class CoralOuttakeIOSim implements CoralOuttakeIO {
  DCMotor gearbox = DCMotor.getNeo550(1);

  private DCMotorSim sim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, 0.5, 25), gearbox);

  private double appliedVoltage = 0.0;

  public CoralOuttakeIOSim() {}

  @Override
  public void updateInputs(CoralOuttakeIOInputs inputs) {
    // Update sim
    appliedVoltage = MathUtil.clamp(appliedVoltage, -12, 12);

    sim.setInput(appliedVoltage);
    sim.update(Constants.loopPeriodSecs);
  }
}
