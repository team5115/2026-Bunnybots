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
    private final SparkMax topMotor;
    private final SparkMax bottomMotor;
    private final RelativeEncoder encoder1;
    private final RelativeEncoder encoder2;
    private final double gearing = 1f / 5f;

    public IntakeIOSparkMax() {
        topMotor = new SparkMax(Constants.TOP_INTAKE_MOTOR_ID, MotorType.kBrushless);
        bottomMotor = new SparkMax(Constants.BOTTOM_INTAKE_MOTOR_ID, MotorType.kBrushless);
        encoder1 = topMotor.getEncoder();
        encoder2 = bottomMotor.getEncoder();

        final SparkMaxConfig motorConfig = new SparkMaxConfig();
        motorConfig.smartCurrentLimit(30, 40).idleMode(IdleMode.kCoast);
        topMotor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        bottomMotor.configure(
                motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        inputs.velocityRPM1 = encoder1.getVelocity() * gearing;
        inputs.velocityRPM2 = encoder2.getVelocity() * gearing;
        inputs.appliedVolts1 = topMotor.getAppliedOutput() * topMotor.getBusVoltage();
        inputs.appliedVolts2 = bottomMotor.getAppliedOutput() * bottomMotor.getBusVoltage();
        inputs.currentAmps1 = topMotor.getOutputCurrent();
        inputs.currentAmps2 = bottomMotor.getOutputCurrent();
        inputs.motorTemperature1 = topMotor.getMotorTemperature();
        inputs.motorTemperature2 = bottomMotor.getMotorTemperature();
    }

    @Override
    public void setPercent(double percent) {
        topMotor.set(percent);
        bottomMotor.set(percent);
    }

    @Override
    public void setVoltage(double volts) {
        topMotor.setVoltage(volts);
        bottomMotor.setVoltage(volts);
    }

    @Override
    public ArrayList<SparkMax> getSparks() {
        ArrayList<SparkMax> sparks = new ArrayList<>();
        sparks.add(topMotor);
        sparks.add(bottomMotor);
        return sparks;
    }
}
