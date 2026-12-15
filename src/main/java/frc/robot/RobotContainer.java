package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.constants.subsystems.DrivetrainTunerConstants;
import frc.robot.subsystems.DrivetrainSubsystem;

public class RobotContainer {
        private double MaxSpeed = 1.0 * DrivetrainTunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts
                                                                                                      // desired top
        private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per

        private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
                        .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive
                                                                                 // motors

        private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
        private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

        private final SendableChooser<Command> autoChooser;

        // Subsystems & commands
        public final DrivetrainSubsystem drivetrain = DrivetrainTunerConstants.createDrivetrainSubsystem();

        private final Telemetry logger = new Telemetry(MaxSpeed);

        private final CommandXboxController driverController;

        public RobotContainer() {
                if (RobotBase.isSimulation() && System.getProperty("os.name").toLowerCase().contains("mac")) {
                        driverController = new MacCommandXboxController(0);
                } else {
                        driverController = new CommandXboxController(0);
                }

                // Configure the trigger bindings
                configureBindings();

                // Configure the default commands
                configureDefaultCommands();

                autoChooser = AutoBuilder.buildAutoChooser();
                SmartDashboard.putData("Auto Chooser", autoChooser);
        }

        private void configureDefaultCommands() {
                drivetrain.setDefaultCommand(drivetrain.applyRequest(
                                () -> drive.withVelocityX(
                                                -driverController.getLeftY() * MaxSpeed)
                                                .withVelocityY(-driverController.getLeftX() * MaxSpeed)
                                                .withRotationalRate(
                                                                -driverController.getRightX() * MaxAngularRate)));
        }

        private void configureBindings() {
                // Idle while the robot is disabled. This ensures the configured
                // neutral mode is applied to the drive motors while disabled.
                final var idle = new SwerveRequest.Idle();
                RobotModeTriggers.disabled().whileTrue(
                                drivetrain.applyRequest(() -> idle).ignoringDisable(true));

                driverController.a().whileTrue(drivetrain.applyRequest(() -> brake));
                driverController.b().whileTrue(drivetrain.applyRequest(() -> point
                                .withModuleDirection(new Rotation2d(-driverController.getRightY(),
                                                -driverController.getLeftX()))));

                // Run SysId routines when holding back/start and X/Y.
                // Note that each routine should be run exactly once in a single log.
                driverController.back().and(driverController.y())
                                .whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
                driverController.back().and(driverController.x())
                                .whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
                driverController.start().and(driverController.y())
                                .whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
                driverController.start().and(driverController.x())
                                .whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

                // Reset the field-centric heading on the right joystick press.
                driverController.rightStick().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

                driverController.leftBumper().onTrue(
                                Commands.runOnce(() -> {
                                        System.out.println("SignalLogger STOPPED: " + SignalLogger.stop());
                                }).ignoringDisable(true));

                driverController.rightBumper().onTrue(
                                Commands.runOnce(() -> {
                                        System.out.println("SignalLogger STARTED: " + SignalLogger.start());
                                }).ignoringDisable(true));

                // Register the swerve telemetry
                drivetrain.registerTelemetry(logger::telemeterize);
        }

        public Command getAutonomousCommand() {
                return autoChooser.getSelected();
        }
}
