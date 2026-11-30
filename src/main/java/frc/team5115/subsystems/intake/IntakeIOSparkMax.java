package frc.team5115.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.team5115.Constants;
import java.util.ArrayList;

public class IntakeIOSparkMax implements IntakeIO {
    private final SparkMax motor1;
    private final SparkMax motor2;
    private final RelativeEncoder encoder1;
    private final RelativeEncoder encoder2;
    private final double gearing = 1f / 5f;

    public IntakeIOSparkMax() {
        motor1 = new SparkMax(Constants.INTAKE_MOTOR_ID_1, MotorType.kBrushless);
        motor2 = new SparkMax(Constants.INTAKE_MOTOR_ID_2, MotorType.kBrushless);
        encoder1 = motor1.getEncoder();
        encoder2 = motor2.getEncoder();

        final SparkMaxConfig motorConfig = new SparkMaxConfig();
        motorConfig.smartCurrentLimit(30, 40).idleMode(IdleMode.kCoast);
        motor1.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        motor2.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        inputs.velocityRPM1 = encoder1.getVelocity() * gearing;
        inputs.velocityRPM2 = encoder2.getVelocity() * gearing;
        inputs.appliedVolts1 = motor1.getAppliedOutput() * motor1.getBusVoltage();
        inputs.appliedVolts2 = motor2.getAppliedOutput() * motor2.getBusVoltage();
        inputs.currentAmps1 = motor1.getOutputCurrent();
        inputs.currentAmps2 = motor2.getOutputCurrent();
        inputs.motorTemperature1 = motor1.getMotorTemperature();
        inputs.motorTemperature2 = motor2.getMotorTemperature();
    }

    @Override
    public void setPercent(double percent) {
        motor1.set(percent);
        motor2.set(percent);
    }

    @Override
    public void setVoltage(double volts) {
        motor1.setVoltage(volts);
        motor2.setVoltage(volts);
    }

    @Override
    public ArrayList<SparkMax> getSparks() {
        ArrayList<SparkMax> sparks = new ArrayList<>();
        sparks.add(motor1);
        sparks.add(motor2);
        return sparks;
    }
}
