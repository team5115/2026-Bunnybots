package frc.team5115;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.team5115.commands.DriveCommands;
import frc.team5115.subsystems.arm.Arm;
import frc.team5115.subsystems.drive.Drivetrain;
import frc.team5115.subsystems.intake.Intake;
import java.util.function.DoubleSupplier;

public class Bindings {
    private final CommandXboxController driveJoy;
    private final CommandXboxController manipJoy;

    private final Drivetrain drivetrain;
    private final Intake intake;
    private final Arm arm;

    public Bindings(Drivetrain drivetrain, Intake intake, Arm arm) {
        this.drivetrain = drivetrain;
        this.intake = intake;
        this.arm = arm;

        // If in single mode, both Controller objects reference the controller on port 0
        driveJoy = new CommandXboxController(0);
        manipJoy = Constants.SINGLE_MODE ? driveJoy : new CommandXboxController(1);
    }

    public boolean joysticksConnected() {
        return driveJoy.isConnected() && manipJoy.isConnected();
    }

    private Command offsetGyro() {
        return Commands.runOnce(() -> drivetrain.zeroGyro(), drivetrain).ignoringDisable(true);
    }

    /**
     * Automation is enabled UNLESS one of the following conditions is true:
     *
     * <ol>
     *   <li>auto is enabled
     *   <li>the robot is disabled
     *   <li>{@code Constants.DISABLE_AUTOMATION} is true
     * </ol>
     *
     * @return a Trigger that rises when automation enables and falls when automation is disabled.
     */
    public Trigger automationEnabled() {
        // return (driveJoy.povCenter().negate())
        //         .or(manipJoy.povCenter().negate())
        return new Trigger(DriverStation::isAutonomousEnabled)
                .or(DriverStation::isDisabled)
                .or(() -> Constants.DISABLE_AUTOMATION)
                .negate();
    }

    /**
     * Configures driver button bindings.<br>
     * </br>
     *
     * <p>Drive Joy:
     *
     * <ul>
     *   <li>Right bummper -> Hold for slow mode
     *   <li>Right Joystick -> Turn robot
     *   <li>Left Joystick -> Move robot
     *   <li>Left Bummper -> Hold for robot relative
     *   <li>X -> Stop Movement
     *   <li>Start -> Reset gyro
     *   <li>POV Up -> Override swerve curent limit to the maximum
     *   <li>POV Down -> Remove swerve current limit override
     * </ul>
     *
     * <br>
     * </br> Manip Joy:
     *
     * <ul>
     *   <li>Y -> Set arm to intake height and hold for intake
     *   <li>B -> Set arm to oven
     *   <li>A -> Set arm to pantry
     *   <li>X -> Stow Arm
     *   <li>Right Trigger -> Deposit carrot
     *   <li>POV Down -> Hold for outtake
     * </ul>
     */
    public void configureButtonBindings(DoubleSupplier kp, DoubleSupplier ki, DoubleSupplier kd) {
        final Trigger slowMode = driveJoy.rightBumper();

        drivetrain.setDefaultCommand(
                DriveCommands.joystickDrive(
                        drivetrain,
                        () -> false,
                        slowMode,
                        () -> -driveJoy.getLeftY(),
                        () -> -driveJoy.getLeftX(),
                        () -> -driveJoy.getRightX()));

        // Hold Y to enable intake mode
        // .toggleOnTrue(
        //         DriveCommands.fieldRelativeHeadingDrive(
        //                 drivetrain,
        //                 slowMode,
        //                 () -> -driveJoy.getLeftY(),
        //                 () -> -driveJoy.getLeftX(),
        //                 () -> -driveJoy.getLeftY(),
        //                 () -> -driveJoy.getLeftX()));

        manipJoy.y().onTrue((arm.intake().andThen(intake.intake()))).onFalse(intake.stop());
        manipJoy
                .povDown()
                .onTrue((arm.intake().andThen(DriveCommands.fancyOuttake(arm, intake))))
                .onFalse(intake.stop());
        manipJoy.povUp().onTrue(intake.intake()).onFalse(intake.stop());

        manipJoy.b().onTrue(arm.oven());

        manipJoy.a().onTrue(arm.pantry());

        manipJoy.x().onTrue(arm.stow());

        manipJoy.rightTrigger().onTrue(DriveCommands.fancyOuttake(arm, intake)).onFalse(intake.stop());

        manipJoy
                .leftBumper()
                .onTrue(arm.changePid(kp.getAsDouble(), ki.getAsDouble(), kd.getAsDouble()));
        // Hold left bumper to drive robot relative
        driveJoy
                .leftBumper()
                .whileTrue(
                        DriveCommands.joystickDrive(
                                drivetrain,
                                () -> true,
                                slowMode,
                                () -> -driveJoy.getLeftY(),
                                () -> -driveJoy.getLeftX(),
                                () -> -driveJoy.getRightX()));

        // driveJoy.rightTrigger().whileTrue(drivetrain.alignToOven());

        driveJoy.x().onTrue(Commands.runOnce(drivetrain::stopWithX, drivetrain));
        driveJoy.start().onTrue(offsetGyro());

        driveJoy.povUp().onTrue(Commands.runOnce(drivetrain::humanOverrideLimit));
        driveJoy.povDown().onTrue(Commands.runOnce(drivetrain::setTeleopCurrentLimits));
    }

    //     private Command rumble(double value) {
    //         return Commands.runOnce(
    //                 () -> {
    //                     driveJoy.setRumble(GenericHID.RumbleType.kBothRumble, value);
    //                     if (manipJoy != null) {
    //                         manipJoy.setRumble(GenericHID.RumbleType.kBothRumble, value);
    //                     }
    //                 });
    //     }
}
