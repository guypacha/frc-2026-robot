// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Kicker;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Vision;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    // HUB auto-aim: same open-loop drive and translation deadband as `drive`; the heading is PID-locked.
    private final SwerveRequest.FieldCentricFacingAngle aimDrive = new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(MaxSpeed * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            // Stick velocities stay in the operator perspective (same as `drive`), but the target heading
            // is given in the blue-origin field frame (matches drivetrain pose and AprilTag layout).
            .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.OperatorPerspective)
            .withTargetDirectionPerspective(SwerveRequest.TargetDirectionPerspectiveValue.BlueAlliance);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    // Which robot side faces the HUB, as a rotation from robot front. 180 deg = back (the shooter shoots out the back).
    private static final Rotation2d kAimRobotSideOffset = Rotation2d.k180deg;
    // TODO(tune): placeholder heading PID gains (output rad/s per rad of error).
    private static final double kAimHeadingKP = 7.0;
    private static final double kAimHeadingKI = 0.0;
    private static final double kAimHeadingKD = 0.2;

    // TODO(tune): how long AimAndShoot feeds (no ball sensor yet) and its overall timeout.
    private static final double kAutoFeedSeconds = 2.5;
    private static final double kAutoShootTimeoutSeconds = 5.0;
    private static final double kAutoAimToleranceDeg = 3.0;

    private final StructPublisher<Pose2d> hubPosePublisher = NetworkTableInstance.getDefault()
            .getStructTopic("AutoAim/HubPose", Pose2d.struct).publish();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandPS5Controller joystick = new CommandPS5Controller(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    @SuppressWarnings("unused") // Vision runs from its periodic(); no commands need it yet
    private final Vision vision = new Vision(drivetrain);
    private final Intake intake = new Intake();
    private final Indexer indexer = new Indexer();
    private final Kicker kicker = new Kicker();
    private final Shooter shooter = new Shooter(
        () -> FieldConstants.distanceToAllianceHubMeters(drivetrain.getState().Pose.getTranslation()),
        () -> FieldConstants.isInAllianceZone(drivetrain.getState().Pose.getTranslation()));

    /* Path follower */
    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        // Named commands must be registered BEFORE the auto chooser is built so autos can resolve them.
        // IntakeOn also runs the indexer slowly, because the teleop intake-assist trigger is off in autonomous.
        NamedCommands.registerCommand("IntakeOn", Commands.parallel(intake.intake(), indexer.intakeAssist()));
        NamedCommands.registerCommand("SpinUp", shooter.spinUpForDistance());
        NamedCommands.registerCommand("AimAndShoot", aimAndShootCommand());

        autoChooser = AutoBuilder.buildAutoChooser(); // no default auto: "None"
        SmartDashboard.putData("Auto Mode", autoChooser);

        configureBindings();

        // Warmup PathPlanner to avoid Java pauses
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Hold L2: keep driving with the left stick while the robot heading is locked on the alliance HUB.
        // (L2 is not used by any other binding.)
        aimDrive.HeadingController.setPID(kAimHeadingKP, kAimHeadingKI, kAimHeadingKD);
        // FieldCentricFacingAngle already enables continuous input over -pi..pi; set it explicitly anyway.
        aimDrive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
        joystick.L2().whileTrue(
            drivetrain.applyRequest(() -> aimAtHub(-joystick.getLeftY() * MaxSpeed, -joystick.getLeftX() * MaxSpeed))
                .beforeStarting(() -> SmartDashboard.putBoolean("AutoAim/Active", true))
                .finallyDo(() -> SmartDashboard.putBoolean("AutoAim/Active", false))
        );
        SmartDashboard.putBoolean("AutoAim/Active", false);

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.cross().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.circle().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        joystick.povUp().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(0.5).withVelocityY(0))
        );
        joystick.povDown().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(-0.5).withVelocityY(0))
        );

        // Run SysId routines when holding create/options and square/triangle.
        // Note that each routine should be run exactly once in a single log.
        joystick.create().and(joystick.triangle()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.create().and(joystick.square()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.options().and(joystick.triangle()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.options().and(joystick.square()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on touchpad press.
        joystick.touchpad().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        // Intake: R1 extends and intakes (wins over L1); L1 alone extends and dumps.
        joystick.R1().whileTrue(intake.intake());
        joystick.L1().and(joystick.R1().negate()).whileTrue(intake.dump());

        // Indexer: no driver buttons, fully automatic.
        // Shooter: hold R2 to spin up to the distance-based speed (R2 has no other binding).
        joystick.R2().whileTrue(shooter.spinUpForDistance());
        // Feeding only while R2 is held and the shooter is at speed.
        Trigger shooterReady = new Trigger(() -> joystick.R2().getAsBoolean() && shooter.isAtSpeed());
        // Feed wins over intake-assist (both require the indexer, so intake-assist is gated off while feeding).
        // Kicker runs at 80% of the shooter's surface speed, only together with the indexer feed.
        shooterReady.whileTrue(Commands.parallel(
            indexer.feed(),
            kicker.feed(() -> Kicker.Constants.kSpeedFractionOfShooter * shooter.getTargetSurfaceSpeedMps())));
        // Teleop only: the running auto requires the indexer (AimAndShoot), so these triggers would cancel it.
        new Trigger(() -> intake.isIntaking() && !shooterReady.getAsBoolean() && !DriverStation.isAutonomous())
            .whileTrue(indexer.intakeAssist());
        new Trigger(() -> intake.isDumping() && !shooterReady.getAsBoolean() && !DriverStation.isAutonomous())
            .whileTrue(indexer.dump());

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    /** Builds the aim request: given field/operator-frame velocities (m/s), heading locked so the aim side faces the HUB. */
    private SwerveRequest aimAtHub(double velocityXMps, double velocityYMps) {
        Translation2d hub = FieldConstants.getAllianceHubCenter();
        hubPosePublisher.set(new Pose2d(hub, Rotation2d.kZero));

        Pose2d robot = drivetrain.getState().Pose; // blue-origin field frame
        Translation2d toHub = hub.minus(robot.getTranslation());
        // Field angle from robot to HUB, minus the side offset so that side (not necessarily the front) faces it.
        Rotation2d target = toHub.getAngle().minus(kAimRobotSideOffset);

        SmartDashboard.putNumber("AutoAim/TargetHeadingDeg", target.getDegrees());
        SmartDashboard.putNumber("AutoAim/HeadingErrorDeg", headingErrorDeg());
        SmartDashboard.putNumber("AutoAim/DistanceToHubMeters", toHub.getNorm());

        return aimDrive
            .withVelocityX(velocityXMps)
            .withVelocityY(velocityYMps)
            .withTargetDirection(target);
    }

    /** Wrapped (-180..180 deg) heading error to the HUB aim target; same math as the AutoAim telemetry. */
    private double headingErrorDeg() {
        Pose2d robot = drivetrain.getState().Pose;
        Rotation2d target = FieldConstants.getAllianceHubCenter().minus(robot.getTranslation())
            .getAngle().minus(kAimRobotSideOffset);
        return MathUtil.inputModulus(target.minus(robot.getRotation()).getDegrees(), -180, 180);
    }

    /**
     * Auto shot: hold position and lock heading on the HUB, spin up for distance, and feed (indexer + kicker)
     * only once the shooter is at speed and heading error is under tolerance. Ends when feeding finishes or on timeout.
     */
    private Command aimAndShootCommand() {
        Command feedWhenReady = Commands.sequence(
            Commands.waitUntil(() -> shooter.isAtSpeed() && Math.abs(headingErrorDeg()) < kAutoAimToleranceDeg),
            Commands.parallel(
                indexer.feed(),
                kicker.feed(() -> Kicker.Constants.kSpeedFractionOfShooter * shooter.getTargetSurfaceSpeedMps()))
                .withTimeout(kAutoFeedSeconds));
        return Commands.deadline(
            feedWhenReady,
            drivetrain.applyRequest(() -> aimAtHub(0.0, 0.0)),
            shooter.spinUpForDistance(),
            // The auto holds every subsystem, so default commands never run inside it: stow explicitly.
            intake.stow())
            .withTimeout(kAutoShootTimeoutSeconds);
    }

    public Command getAutonomousCommand() {
        /* Run the path selected from the auto chooser */
        return autoChooser.getSelected();
    }
}
