package frc.team5115.subsystems.arm;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.team5115.Constants;

import java.util.ArrayList;

public class ArmIOSparkMax implements ArmIO {
    private final SparkMax motor;

    private final AbsoluteEncoder absoluteEncoder;
    private final SparkClosedLoopController loopController;

    public ArmIOSparkMax() {
        motor = new SparkMax(Constants.ARM_MOTOR_ID, MotorType.kBrushless);
        absoluteEncoder = motor.getAbsoluteEncoder();
        loopController = motor.getClosedLoopController();

        final SparkMaxConfig motorConfig = new SparkMaxConfig();
        motorConfig.smartCurrentLimit(40, 40).idleMode(IdleMode.kBrake).inverted(true);
        motorConfig.absoluteEncoder.positionConversionFactor(360);

        ClosedLoopConfig closedLoopConfig = new ClosedLoopConfig();
        closedLoopConfig.p(0.01).i(0.0).d(0.0);
        closedLoopConfig.feedForward.kV(0.838).kG(0.62983).kA(0.94448).kS(0.97072);
        motorConfig.apply(closedLoopConfig);

        motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public ArrayList<SparkMax> getSparks() {
        ArrayList<SparkMax> sparks = new ArrayList<>();
        sparks.add(motor);
        return sparks;
    }

    @Override
    public void setArmVoltage(double volts) {
        motor.setVoltage(volts);
    }

    @Override
    public void updateInputs(ArmIOInputs inputs) {
        inputs.armVelocityRPM = absoluteEncoder.getVelocity() * 60.0;
        inputs.armAngle = Rotation2d.fromDegrees(absoluteEncoder.getPosition());
        inputs.currentAmps = motor.getOutputCurrent();
        inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
    }

    @Override
    public void setArmAngle(double angle) {
        loopController.setSetpoint(angle, ControlType.kPosition);
    }

    @Override
    public void setArmAngle(double angle, ControlType type) {
        loopController.setSetpoint(angle, type);
    }
}
