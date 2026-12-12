package frc.team5115;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.util.function.BooleanConsumer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.team5115.commands.AutoCommands;
import frc.team5115.subsystems.arm.Arm;
import frc.team5115.subsystems.arm.Arm.Position;
import frc.team5115.subsystems.arm.ArmIO;
import frc.team5115.subsystems.arm.ArmIOSim;
import frc.team5115.subsystems.arm.ArmIOSparkMax;
import frc.team5115.subsystems.drive.Drivetrain;
import frc.team5115.subsystems.drive.GyroIO;
import frc.team5115.subsystems.drive.GyroIONavx;
import frc.team5115.subsystems.drive.GyroIOSim;
import frc.team5115.subsystems.drive.ModuleIO;
import frc.team5115.subsystems.drive.ModuleIOSim;
import frc.team5115.subsystems.drive.ModuleIOSparkMax;
import frc.team5115.subsystems.intake.Intake;
import frc.team5115.subsystems.intake.IntakeIO;
import frc.team5115.subsystems.intake.IntakeIOSim;
import frc.team5115.subsystems.intake.IntakeIOSparkMax;
import frc.team5115.subsystems.vision.PhotonVision;
import frc.team5115.subsystems.vision.PhotonVisionIO;
import frc.team5115.subsystems.vision.PhotonVisionIOReal;
import frc.team5115.subsystems.vision.PhotonVisionIOSim;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    // Subsystems
    private final GyroIO gyro;
    private final Drivetrain drivetrain;
    private final PhotonVision vision;
    private final Intake intake;
    private final Arm arm;

    private final RobotFaults faults;
    // Controllers
    private final Bindings bindings;

    // Dashboard inputs
    private final LoggedDashboardChooser<Command> autoChooser;
    

    private final BooleanSupplier hitTargetSupplier;
    private final BooleanConsumer hitTargetConsumer;

    // Setpoint suppliers
    private final DoubleSupplier intakeSP;
    private final DoubleSupplier stowedSP;
    private final DoubleSupplier ovenSP;
    private final DoubleSupplier pantrySP;

    // Arm Pid suppliers
    private final DoubleSupplier kP;
    private final DoubleSupplier kI;
    private final DoubleSupplier kD;

    // PathPlanner OTF
    private static final PathConstraints PATHFINDING_CONSTRAINTS =
            new PathConstraints(
                    4.0,
                    4.0, // max speed (m/s) and max accel (m/s^2)
                    Units.degreesToRadians(540),
                    Units.degreesToRadians(720)); // angular velocity and accel

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        FlippingUtil.symmetryType =
                FlippingUtil.FieldSymmetry
                        .kRotational; // flips across the centerline, remember this is here!
        switch (Constants.currentMode) {
            case REAL:
                gyro = new GyroIONavx();
                intake = new Intake(new IntakeIOSparkMax());
                drivetrain =
                        new Drivetrain(
                                gyro,
                                new ModuleIOSparkMax(0),
                                new ModuleIOSparkMax(1),
                                new ModuleIOSparkMax(2),
                                new ModuleIOSparkMax(3),
                                (pose) -> {});
                vision = new PhotonVision(new PhotonVisionIOReal(), drivetrain);
                arm = new Arm(new ArmIOSparkMax());

                break;
            case SIM:
                // Sim robot, instantiate physics sim IO implementations
                MapleSim.initializeArena();
                final var swerveSim = MapleSim.getSwerveSim();
                gyro = new GyroIOSim(swerveSim.getGyroSimulation());
                intake = new Intake(new IntakeIOSim());
                drivetrain =
                        new Drivetrain(
                                gyro,
                                new ModuleIOSim(swerveSim.getModules()[0]),
                                new ModuleIOSim(swerveSim.getModules()[1]),
                                new ModuleIOSim(swerveSim.getModules()[2]),
                                new ModuleIOSim(swerveSim.getModules()[3]),
                                swerveSim::setSimulationWorldPose);
                vision = new PhotonVision(new PhotonVisionIOSim(), drivetrain);
                arm = new Arm(new ArmIOSim());
                break;

            default:
                // Replayed robot, disable IO implementations
                gyro = new GyroIO() {};
                intake = new Intake(new IntakeIO() {});
                drivetrain =
                        new Drivetrain(
                                gyro,
                                new ModuleIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {},
                                (pose) -> {});
                vision = new PhotonVision(new PhotonVisionIO() {}, drivetrain);
                arm = new Arm(new ArmIO() {});

                break;
        }

        // Register auto commands for pathplanner
        registerCommands();

        // Set up auto routines
        autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

        autoChooser.addOption(
                "5 Carrot Auto B",
                new PathPlannerAuto("5 Carrot Auto", true));

        // Set up SysId routines
        autoChooser.addOption(
                "Drive SysId (Quasistatic Forward)",
                drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption(
                "Drive SysId (Quasistatic Reverse)",
                drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        autoChooser.addOption(
                "Drive SysId (Dynamic Forward)", drivetrain.sysIdDynamic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption(
                "Drive SysId (Dynamic Reverse)", drivetrain.sysIdDynamic(SysIdRoutine.Direction.kReverse));

        autoChooser.addOption(
                "Drive Spin SysId (Quasistatic Forward)",
                drivetrain.sysIdSpinQuasistatic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption(
                "Drive Spin SysId (Quasistatic Reverse)",
                drivetrain.sysIdSpinQuasistatic(SysIdRoutine.Direction.kReverse));
        autoChooser.addOption(
                "Drive Spin SysId (Dynamic Forward)",
                drivetrain.sysIdSpinDynamic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption(
                "Drive Spin SysId (Dynamic Reverse)",
                drivetrain.sysIdSpinDynamic(SysIdRoutine.Direction.kReverse));

        autoChooser.addOption(
                "Arm SysId (Quasistatic Forward)", arm.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption(
                "Shooter SysId (Quasistatic Reverse)",
                arm.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        autoChooser.addOption(
                "Arm SysId (Dynamic Forward)", arm.sysIdDynamic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption(
                "Arm SysId (Dynamic Reverse)", arm.sysIdDynamic(SysIdRoutine.Direction.kReverse));

        autoChooser.addOption(
                "Wheel Radius Characterization", AutoCommands.wheelRadiusCharacterization(drivetrain));
        autoChooser.addOption("In-Code Drive FF", AutoCommands.feedforwardCharacterization(drivetrain));
        autoChooser.addOption("Translate All SysIds", drivetrain.translateAllSysIds());
        autoChooser.addOption("Spin All SysIds", drivetrain.spinAllSysIds());

        final String targetKey = "HitTarget?";
        SmartDashboard.putBoolean(targetKey, false);

        hitTargetSupplier = () -> SmartDashboard.getBoolean(targetKey, false);
        hitTargetConsumer = (v) -> SmartDashboard.putBoolean(targetKey, v);

        final String intakeAngleKey = "Intake Angle Input";
        SmartDashboard.putNumber(intakeAngleKey, Position.INTAKE.rotation.getDegrees());
        intakeSP =
                () -> SmartDashboard.getNumber(intakeAngleKey, Position.INTAKE.rotation.getDegrees());

        final String stowedAngleKey = "Stowed Angle Input";
        final double posStow = Position.STOWED.rotation.getDegrees(); // in degrees
        SmartDashboard.putNumber(stowedAngleKey, posStow);
        stowedSP = () -> SmartDashboard.getNumber(stowedAngleKey, posStow);

        final String ovenAngleKey = "Oven Angle Input";
        SmartDashboard.putNumber(ovenAngleKey, Position.OVEN.rotation.getDegrees());
        ovenSP = () -> SmartDashboard.getNumber(ovenAngleKey, Position.OVEN.rotation.getDegrees());

        final String pantryAngleKey = "Pantry Angle Input";
        SmartDashboard.putNumber(pantryAngleKey, Position.PANTRY.rotation.getDegrees());
        pantrySP =
                () -> SmartDashboard.getNumber(pantryAngleKey, Position.PANTRY.rotation.getDegrees());

        final String armPKey = "Arm P supplier";
        SmartDashboard.putNumber(armPKey, arm.pid.getP());
        kP = () -> SmartDashboard.getNumber(armPKey, arm.pid.getP());

        final String armIKey = "Arm I supplier";
        SmartDashboard.putNumber(armIKey, arm.pid.getI());
        kI = () -> SmartDashboard.getNumber(armIKey, arm.pid.getI());

        final String armDKey = "Arm D supplier";
        SmartDashboard.putNumber(armDKey, arm.pid.getD());
        kD = () -> SmartDashboard.getNumber(armDKey, arm.pid.getD());

        // Initialize bindings and robot faults
        bindings = new Bindings(drivetrain, intake, arm);
        faults = new RobotFaults(drivetrain, vision, bindings::joysticksConnected, intake, arm);

        bindings.configureButtonBindings(kP, kI, kD);
    }

    /** Register commands for pathplanner to use in autos. */
    private void registerCommands() {
        NamedCommands.registerCommand("Intake", AutoCommands.intake(intake, arm));

        NamedCommands.registerCommand("Deposit Oven", AutoCommands.deposit(intake, arm));

        System.out.println("Registered Commands");
    }

    /** AutonomousPathReplanning - 12/03 TBD TODO: Finish Path and Simulate */
//     public Command getHybridAuto() {
//         try {
//             // Load Chor Paths
//             PathPlannerPath choreoOvenCenter =
//                     PathPlannerPath.fromChoreoTrajectory("Oven_to_Bottom_Center");
//             PathPlannerPath choreoCenterOven =
//                     PathPlannerPath.fromChoreoTrajectory("Bottom_Center_to_Oven");

//             // Target pose for dynamic OTF
//             Pose2d bottomCarrotPickupPose = new Pose2d(6.125, 3.15, Rotation2d.fromDegrees(0));

//             return Commands.sequence(
//                     AutoBuilder.followPath(choreoOvenCenter),
//                     Commands.parallel(
//                             AutoBuilder.pathfindToPose(bottomCarrotPickupPose, PATHFINDING_CONSTRAINTS, 0.0),
//                             NamedCommands.getCommand("Intake")));

//         } catch (Exception e) {
//             return Commands.print("Failed to load Choreo paths");
//         }
//     }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return autoChooser.get();
    }

    public void robotPeriodic() {
        if (hitTargetSupplier.getAsBoolean()) {
            hitTargetConsumer.accept(false);
        }

        Position.INTAKE.changeSP(Rotation2d.fromDegrees(intakeSP.getAsDouble()));
        Position.STOWED.changeSP(Rotation2d.fromDegrees(stowedSP.getAsDouble()));
        Position.OVEN.changeSP(Rotation2d.fromDegrees(ovenSP.getAsDouble()));
        Position.PANTRY.changeSP(Rotation2d.fromDegrees(pantrySP.getAsDouble()));

        Logger.recordOutput("Info/IsRedAlliance?", Constants.isRedAlliance());
        Logger.recordOutput("Info/IsAutomationEnabled?", bindings.automationEnabled());

        faults.periodic();
    }

    public void simPeriodic() {
        MapleSim.simPeriodic(intake);
    }

    public void teleopInit() {
        drivetrain.setTeleopCurrentLimits();
    }

    public void disabledInit() {
        vision.framerateLimiter();
    }

    public void enabledInit() {
        vision.framerateDeLimiter();
    }

    public void autoInit() {
        drivetrain.setAutoCurrentLimits();
        // TODO offset the gyro to compensate for auto starting pose
        // ? How exactly do we do this considering our autos start (and end) in different rotations?
        drivetrain.zeroGyro();
        // drivetrain.zeroGyro(drivetrain.getPose().getRotation());

        if (Constants.currentMode == Constants.Mode.SIM) {
            MapleSim.resetForAuto();
        }
    }
}
