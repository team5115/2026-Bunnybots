package frc.team5115.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.team5115.Constants;

public class IntakeIOSim implements IntakeIO {
    private final DCMotorSim sim1;
    private final DCMotorSim sim2;
    private double appliedVolts1;
    private double appliedVolts2;

    public IntakeIOSim() {
        final DCMotor motor1 = DCMotor.getNEO(1);
        final DCMotor motor2 = DCMotor.getNEO(1);
        sim1 = new DCMotorSim(LinearSystemId.createDCMotorSystem(motor1, 0.0002, 1.0), motor1);
        sim2 = new DCMotorSim(LinearSystemId.createDCMotorSystem(motor1, 0.0002, 1.0), motor2);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        sim1.update(Constants.LOOP_PERIOD_SECS);
        sim2.update(Constants.LOOP_PERIOD_SECS);
        inputs.velocityRPM1 = sim1.getAngularVelocityRPM();
        inputs.velocityRPM2 = sim2.getAngularVelocityRPM();
        inputs.appliedVolts1 = appliedVolts1;
        inputs.appliedVolts2 = appliedVolts2;
        inputs.currentAmps1 = Math.abs(sim1.getCurrentDrawAmps());
        inputs.currentAmps2 = Math.abs(sim1.getCurrentDrawAmps());
    }

    @Override
    public void setVoltage(double volts) {
        appliedVolts1 = MathUtil.clamp(volts, -12.0, +12.0);
        appliedVolts2 = appliedVolts1;
        sim1.setInputVoltage(appliedVolts1);
        sim2.setInputVoltage(appliedVolts2);
    }

    @Override
    public void setPercent(double percent) {
        appliedVolts1 = MathUtil.clamp(percent * 12, -12.0, +12.0);
        appliedVolts2 = appliedVolts1;
        sim1.setInputVoltage(appliedVolts1);
        sim2.setInputVoltage(appliedVolts2);
    }
}
