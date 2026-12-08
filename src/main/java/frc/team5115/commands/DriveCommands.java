package frc.team5115.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.team5115.Constants.SwerveConstants;
import frc.team5115.subsystems.arm.Arm;
import frc.team5115.subsystems.arm.Arm.Position;
import frc.team5115.subsystems.drive.Drivetrain;
import frc.team5115.subsystems.intake.Intake;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class DriveCommands {
    private static final double DEADBAND = 0.1;

    private static final double LINEAR_N = 9.0;
    private static final double LINEAR_K = 1.0;

    // TODO maybe modify slow mode speed?
    private static final double SLOW_MODE_MULTIPLIER = 0.10;

    private DriveCommands() {}

    /**
     * Field or robot relative drive command using two joysticks (controlling linear and angular
     * velocities).
     */
    public static Command joystickDrive(
            Drivetrain drivetrain,
            BooleanSupplier robotRelative,
            BooleanSupplier slowMode,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier omegaSupplier) {
        return Commands.run(
                () -> {
                    double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

                    omega = Math.copySign(responseCurve(omega, 3.0, 0.32), omega);
                    final LinearVelocity v = calculateLinearVelocity(slowMode, xSupplier, ySupplier);

                    omega *=
                            SwerveConstants.MAX_ANGULAR_SPEED
                                    * (slowMode.getAsBoolean() ? SLOW_MODE_MULTIPLIER : 1.0);
                    drivetrain.runVelocity(
                            robotRelative.getAsBoolean()
                                    ? new ChassisSpeeds(v.x, v.y, omega)
                                    : ChassisSpeeds.fromFieldRelativeSpeeds(
                                            v.x, v.y, omega, drivetrain.getGyroRotation()),
                            false);
                },
                drivetrain);
    }

    private static Rotation2d calculateLinearDirection(double x, double y) {
        if (x == 0 && y == 0) {
            return new Rotation2d();
        }
        return new Rotation2d(x, y);
    }

    private static double calculateLinearMagnitude(double x, double y) {
        final double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND);
        return responseCurve(linearMagnitude, LINEAR_N, LINEAR_K);
    }

    private static LinearVelocity calculateLinearVelocity(
            BooleanSupplier slowMode, DoubleSupplier xSupplier, DoubleSupplier ySupplier) {
        final double x = xSupplier.getAsDouble();
        final double y = ySupplier.getAsDouble();
        final Translation2d linearVelocity =
                new Pose2d(new Translation2d(), calculateLinearDirection(x, y))
                        .transformBy(new Transform2d(calculateLinearMagnitude(x, y), 0.0, new Rotation2d()))
                        .getTranslation();
        final double multiplier = slowMode.getAsBoolean() ? SLOW_MODE_MULTIPLIER : 1.0;
        final double vx = linearVelocity.getX() * SwerveConstants.MAX_LINEAR_SPEED * multiplier;
        final double vy = linearVelocity.getY() * SwerveConstants.MAX_LINEAR_SPEED * multiplier;
        return new LinearVelocity(vx, vy);
    }

    /**
     * @param x input value [0,1]
     * @param n power [0,infinity)
     * @param k offset [0,infinity)
     * @return the controller responce curve [0,1]
     */
    private static double responseCurve(double x, double n, double k) {
        x = Math.abs(MathUtil.clamp(x, -1, +1));
        return (Math.pow(x + k, n) + (x - 1) * Math.pow(k, n)) / Math.pow(1 + k, n);
    }

    private static class LinearVelocity {
        public final double x;
        public final double y;

        LinearVelocity(double vx, double vy) {
            x = vx;
            y = vy;
        }
    }

    /**
     * Outtakes at diffrent speeds depending on arm angle
     *
     * @param arm
     * @param intake
     * @return
     */
    public static Command fancyOuttake(Arm arm, Intake intake) {
        if (arm.getPosition() == Position.PANTRY) {
            return intake.pantryVomit();
        } else if (arm.getPosition() == Position.STOWED) {
            return intake.stop();
        } else {
            return intake.vomit();
        }
    }
}

// meow meow meow meooooowwwwwww :3
