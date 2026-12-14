package frc.team5115.subsystems.arm;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.team5115.Constants;
import frc.team5115.util.MotorContainer;
import java.util.ArrayList;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase implements MotorContainer {
    private final ArmIO io;
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
    public final PIDController pid;
    private final SysIdRoutine sysId;
    public Trigger filterTrigger;
    private Position position = Position.INTAKE;

    public enum Position {
        INTAKE(44.6),
        STOWED(-112),
        OVEN(11),
        PANTRY(-40);

        public Rotation2d rotation;

        Position(double angleDeg) {
            rotation = Rotation2d.fromDegrees(angleDeg);
        }

        public void changeSP(Rotation2d newRotation) {
            this.rotation = newRotation;
        }
    }

    public Arm(ArmIO io) {
        this.io = io;

        switch (Constants.currentMode) {
            case REAL:
            case REPLAY:
                pid = new PIDController(0.15, 0.0, 0);
                break;
            case SIM:
                pid = new PIDController(0.1, 0.0, 0.0);
                break;
            default:
                pid = new PIDController(0.0, 0.0, 0.0);
                break;
        }

        pid.setTolerance(0.5);
        pid.setSetpoint(position.rotation.getDegrees());

        sysId =
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                Volts.of(6).div(Seconds.of(1)),
                                Volts.of(12),
                                Seconds.of(10),
                                (state) -> Logger.recordOutput("Arm/SysIdState", state.toString())),
                        new SysIdRoutine.Mechanism(
                                (voltage) -> io.setArmVoltage(voltage.magnitude()), null, this));
    }

    public ArrayList<SparkMax> getSparks() {
        return io.getSparks();
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Arm", inputs);
        Logger.recordOutput("Arm/RealVelocityRadsPerSec", inputs.armVelocityRPM / 60d * 2d * Math.PI);
        Logger.recordOutput(
                "Arm/RealAngleRads",
                MathUtil.inputModulus(inputs.armAngle.getRadians(), -Math.PI, Math.PI));
        double angleDegrees = MathUtil.inputModulus(inputs.armAngle.getDegrees(), -180, 180);
        Logger.recordOutput("Arm/Real Degrees", angleDegrees);
        Logger.recordOutput("Arm/Setpoint Degrees", pid.getSetpoint());
        Logger.recordOutput("Arm/At Setpoint?", pid.atSetpoint());

        // Update the pids
        double voltage = pid.calculate(MathUtil.inputModulus(inputs.armAngle.getDegrees(), -180, 180));

        voltage = MathUtil.clamp(voltage, -10, +10);

        // Remove voltage from arm if at a hard stop
        if (position == Position.INTAKE
                && Math.abs(inputs.armAngle.getDegrees() - pid.getSetpoint()) < 8) {
            voltage = 0;
        }
        if (position == Position.STOWED
                && Math.abs(inputs.armAngle.getDegrees() - pid.getSetpoint()) < 1) {
            voltage = 0;
        }

        if (Math.abs(voltage) < 0.1) {
            voltage = 0;
        }

        io.setArmVoltage(voltage);
    }

    public Command waitForSetpoint(double timeout) {
        return Commands.waitUntil(() -> pid.atSetpoint()).withTimeout(timeout);
    }

    public Command setAngle(Position setpoint) {
        return Commands.runOnce(
                () -> {
                    pid.setSetpoint(setpoint.rotation.getDegrees());
                    position = setpoint;
                });
    }

    public Command goToAngle(Position setpoint, double timeout) {
        return setAngle(setpoint).andThen(waitForSetpoint(timeout));
    }

    public Command changePid(double kp, double ki, double kd) {
        return Commands.runOnce(
                () -> {
                    pid.setP(kp);
                    pid.setP(kp);
                    pid.setP(kp);
                },
                this);
    }

    @AutoLogOutput
    public Position getPosition() {
        return this.position;
    }

    public Command stow() {
        return setAngle(Position.STOWED);
    }

    public Command intake() {
        return setAngle(Position.INTAKE);
    }

    public Command oven() {
        return setAngle(Position.OVEN);
    }

    public Command pantry() {
        return setAngle(Position.PANTRY);
    }

    public void stop() {
        io.setArmVoltage(0);
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysId.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysId.dynamic(direction);
    }
}
