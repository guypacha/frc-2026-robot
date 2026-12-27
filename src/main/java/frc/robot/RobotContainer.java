// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Optional;

import com.pathplanner.lib.commands.FollowPathCommand;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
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
    // Aim tolerance from how far sideways a shot may land and still go in: atan(lateral / distance), so far shots
    // need a tighter heading than close ones (one fixed angle is too strict up close, too loose far away).
    // TODO(tune): 0.25 m is a guess at half the HUB opening minus a FUEL radius and margin; check on the field.
    private static final double kAimLateralToleranceMeters = 0.25;
    private static final double kMinAimToleranceDeg = 2.0;
    // Not aimed while the robot is still swinging toward the target: without this, a fast turn passes through
    // the tolerance, the hold below keeps it "aimed", and FUEL is fed ~10 deg off (seen in sim, shoot-on-move).
    // Tracking a target while driving 2 m/s at 2.5 m needs ~45 deg/s, so 120 deg/s leaves room for that.
    // TODO(tune): check on the robot.
    private static final double kMaxAimTurnRateDegPerSec = 120.0;
    // ShootOnMove only aims and feeds this far inside our ALLIANCE ZONE: half the bumper diagonal (0.60 m for
    // 0.91 x 0.78 m bumpers) plus 5 cm, so no corner can swing over the line while turning.
    private static final double kBumperLengthMeters = 0.91;
    private static final double kBumperWidthMeters = 0.78;
    private static final double kShootZoneMarginMeters =
        Math.hypot(kBumperLengthMeters / 2.0, kBumperWidthMeters / 2.0) + 0.05;
    // Keep feeding through short aim wobbles: the on-target check must be false this long before feeding stops.
    // Without it, a moving robot hovering at the tolerance makes the indexer stutter on and off.
    private static final double kAimHoldSeconds = 0.15;
    // TODO(tune): no feeding above this robot speed. The time-of-flight table is a guess, and the miss grows with
    // speed (0.1 s of error at 4 m/s = 40 cm). Raise it once the table is measured on the robot.
    private static final double kMaxShootingSpeedMps = 2.0;
    // ShootOnMove spins up to shot speed only this far before the shooting zone; idle before that.
    private static final double kSpinUpLeadMeters = 1.5;
    private final Debouncer autoAimDebouncer = new Debouncer(kAimHoldSeconds, DebounceType.kFalling);
    private final Debouncer teleopAimDebouncer = new Debouncer(kAimHoldSeconds, DebounceType.kFalling);
    private static final double kShootOnMoveTimeoutSeconds = 8.0;
    private boolean shootOnMoveActive = false;
    /** Teleop: feeding has started during this R2 press. */
    private boolean feedStarted = false;

    private final StructPublisher<Pose2d> hubPosePublisher = NetworkTableInstance.getDefault()
            .getStructTopic("AutoAim/HubPose", Pose2d.struct).publish();
    private final StructPublisher<Pose2d> virtualTargetPublisher = NetworkTableInstance.getDefault()
            .getStructTopic("AutoAim/VirtualTarget", Pose2d.struct).publish();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandPS5Controller joystick = new CommandPS5Controller(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    @SuppressWarnings("unused") // Vision runs from its periodic(); no commands need it yet
    private final Vision vision = new Vision(drivetrain);
    private final Intake intake = new Intake();
    private final Indexer indexer = new Indexer();
    private final Kicker kicker = new Kicker();
    // Shooter speed comes from the shoot-on-the-move distance (equals the real HUB distance when standing still).
    private final Shooter shooter = new Shooter(
        () -> shot().effectiveDistanceMeters(),
        () -> FieldConstants.isInAllianceZone(drivetrain.getState().Pose.getTranslation()));

    /* Path follower */
    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        // Named commands must be registered BEFORE the auto chooser is built so autos can resolve them.
        // IntakeOn also runs the indexer slowly, because the teleop intake-assist trigger is off in autonomous.
        NamedCommands.registerCommand("IntakeOn", Commands.parallel(intake.intake(), indexer.intakeAssist()));
        NamedCommands.registerCommand("SpinUp", shooter.spinUpForDistance());
        NamedCommands.registerCommand("AimAndShoot", aimAndShootCommand());
        NamedCommands.registerCommand("ShootOnMove", shootOnMoveCommand());
        NamedCommands.registerCommand("AimUntilShot", aimUntilShotCommand());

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
        // While L2 auto-aim is held (for example shooting on the move), also wait until the heading is on target.
        Trigger shooterReady = new Trigger(() -> joystick.R2().getAsBoolean() && shooter.isAtSpeed()
            && robotSpeedMps() <= kMaxShootingSpeedMps
            && (!joystick.L2().getAsBoolean()
                || teleopAimDebouncer.calculate(isAimedAtTarget())));
        // Feed wins over intake-assist (both require the indexer, so intake-assist is gated off while feeding).
        // The kicker starts the first time the shooter is ready and keeps running until R2 is released: stopping it on
        // every shooter dip braked FUEL that was already in it, and those shots fell short (seen on the robot 2026-12-27).
        Trigger shooting = new Trigger(() -> {
            feedStarted = joystick.R2().getAsBoolean() && (feedStarted || shooterReady.getAsBoolean());
            return feedStarted;
        });
        shooting.whileTrue(kicker.feed());
        // The indexer waits for the kicker's speed, and pauses while the shooter recovers.
        new Trigger(() -> shooterReady.getAsBoolean() && kicker.isReadyToFeed()).whileTrue(indexer.feed());
        // Teleop only: the running auto requires the indexer (AimAndShoot), so these triggers would cancel it.
        new Trigger(() -> intake.isIntaking() && !feedStarted && !DriverStation.isAutonomous())
            .whileTrue(indexer.intakeAssist());
        new Trigger(() -> intake.isDumping() && !feedStarted && !DriverStation.isAutonomous())
            .whileTrue(Commands.parallel(indexer.dump(), kicker.dump()));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    /** Builds the aim request: given field/operator-frame velocities (m/s), heading locked so the aim side faces the HUB. */
    private SwerveRequest aimAtHub(double velocityXMps, double velocityYMps) {
        // Aim the shooter side at the shoot-on-the-move target (the HUB itself when standing still).
        ShotCalculator.Solution shot = shot();
        Rotation2d target = shot.aimHeading();
        publishAim(shot);

        return aimDrive
            .withVelocityX(velocityXMps)
            .withVelocityY(velocityYMps)
            .withTargetDirection(target);
    }

    /** Wrapped (-180..180 deg) heading error to the HUB aim target; same math as the AutoAim telemetry. */
    private double headingErrorDeg() {
        Pose2d robot = drivetrain.getState().Pose;
        return MathUtil.inputModulus(shot().aimHeading().minus(robot.getRotation()).getDegrees(), -180, 180);
    }

    /** Heading error is small enough that the shot lands within kAimLateralToleranceMeters of the target. */
    private boolean isAimedAtTarget() {
        double toleranceDeg = Math.max(kMinAimToleranceDeg,
            Math.toDegrees(Math.atan2(kAimLateralToleranceMeters, shot().effectiveDistanceMeters())));
        double turnRateDegPerSec = Math.toDegrees(drivetrain.getState().Speeds.omegaRadiansPerSecond);
        return Math.abs(headingErrorDeg()) < toleranceDeg && Math.abs(turnRateDegPerSec) < kMaxAimTurnRateDegPerSec;
    }

    /** Shoot-on-the-move solution for the current pose and velocity, at our alliance's HUB. */
    private ShotCalculator.Solution shot() {
        var state = drivetrain.getState();
        ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, state.Pose.getRotation());
        return ShotCalculator.solve(state.Pose.getTranslation(), fieldSpeeds,
            FieldConstants.getAllianceHubCenter(), kAimRobotSideOffset);
    }

    private void publishAim(ShotCalculator.Solution shot) {
        hubPosePublisher.set(new Pose2d(FieldConstants.getAllianceHubCenter(), Rotation2d.kZero));
        virtualTargetPublisher.set(new Pose2d(shot.virtualTarget(), Rotation2d.kZero));
        SmartDashboard.putNumber("AutoAim/TargetHeadingDeg", shot.aimHeading().getDegrees());
        SmartDashboard.putNumber("AutoAim/HeadingErrorDeg", headingErrorDeg());
        SmartDashboard.putNumber("AutoAim/DistanceToHubMeters",
            FieldConstants.distanceToAllianceHubMeters(drivetrain.getState().Pose.getTranslation()));
        SmartDashboard.putNumber("AutoAim/EffectiveDistanceMeters", shot.effectiveDistanceMeters());
    }

    /** Inside our ALLIANCE ZONE with a margin: clear of the TRENCH, so turning to aim is allowed. */
    private boolean inShootingZone() {
        return inAllianceZoneWithMargin(kShootZoneMarginMeters);
    }

    /** Within kSpinUpLeadMeters of the shooting zone (or in it): time to spin up to shot speed. */
    private boolean nearShootingZone() {
        return inAllianceZoneWithMargin(kShootZoneMarginMeters - kSpinUpLeadMeters);
    }

    /** In our ALLIANCE ZONE at least {@code margin} m inside its edge (a negative margin reaches past the edge). */
    private boolean inAllianceZoneWithMargin(double margin) {
        Translation2d p = drivetrain.getState().Pose.getTranslation();
        // Shift the point toward the NEUTRAL ZONE by the margin: still in the zone means at least that far inside.
        double towardNeutral = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red
            ? -margin : margin;
        return FieldConstants.isInAllianceZone(p.plus(new Translation2d(towardNeutral, 0.0)));
    }

    private double robotSpeedMps() {
        var speeds = drivetrain.getState().Speeds;
        return Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    }

    /** In the shooting zone, shooter at speed and heading on the moving-shot target. */
    private boolean readyToFeed() {
        // Zone is inside the hold: an aim reached just before entering the zone must not let it feed off target.
        boolean onTargetInZone = autoAimDebouncer.calculate(inShootingZone() && isAimedAtTarget());
        return inShootingZone() && shooter.isAtSpeed() && onTargetInZone && robotSpeedMps() <= kMaxShootingSpeedMps;
    }

    /**
     * Auto: shoot while the path keeps driving. Runs in parallel with a path (it does not require the drivetrain).
     * Once inside the shooting zone it overrides the path's heading to aim at the moving-shot target and spins up
     * for that distance. It feeds only while ready (in zone, at speed, on target) and ends after kAutoFeedSeconds of
     * feeding in total. Must not overlap an IntakeOn zone (both need the indexer). Pair it with AimUntilShot after
     * the path, so the heading stays on target if the path stops before the feeding is done.
     */
    private Command shootOnMoveCommand() {
        final double[] fedSeconds = {0.0};
        final double[] lastTime = {0.0};
        Command feedWhileReady = Commands.sequence(
            Commands.waitUntil(this::readyToFeed),
            // Like teleop: the kicker keeps running, only the indexer pauses.
            Commands.parallel(
                kicker.feed(),
                Commands.repeatingSequence(
                    Commands.waitUntil(() -> readyToFeed() && kicker.isReadyToFeed()),
                    indexer.feed().onlyWhile(this::readyToFeed))));
        Command countFeedTime = Commands.run(() -> {
            double now = Timer.getFPGATimestamp();
            if (readyToFeed() && kicker.isReadyToFeed()) {
                fedSeconds[0] += now - lastTime[0];
            }
            lastTime[0] = now;
        });
        return Commands.parallel(feedWhileReady, countFeedTime)
            .until(() -> fedSeconds[0] >= kAutoFeedSeconds)
            .deadlineFor(shooter.spinUpForDistanceWhen(this::nearShootingZone), intake.stow(),
                Commands.run(() -> publishAim(shot())))
            .beforeStarting(() -> {
                fedSeconds[0] = 0.0;
                lastTime[0] = Timer.getFPGATimestamp();
                shootOnMoveActive = true;
                PPHolonomicDriveController.setRotationTargetOverride(
                    () -> inShootingZone() ? Optional.of(shot().aimHeading()) : Optional.empty());
            })
            .finallyDo(() -> {
                shootOnMoveActive = false;
                PPHolonomicDriveController.setRotationTargetOverride(Optional::empty);
            })
            .withTimeout(kShootOnMoveTimeoutSeconds)
            .withName("ShootOnMove");
    }

    /** Auto, after a ShootOnMove path: hold the robot still and aimed until that ShootOnMove has finished. */
    private Command aimUntilShotCommand() {
        return drivetrain.applyRequest(() -> aimAtHub(0.0, 0.0))
            .until(() -> !shootOnMoveActive)
            .withName("AimUntilShot");
    }

    /**
     * Auto shot: hold position and lock heading on the HUB, spin up for distance, and feed (indexer + kicker)
     * only once the shooter is at speed and heading error is under tolerance. Ends when feeding finishes or on timeout.
     */
    private Command aimAndShootCommand() {
        Command feedWhenReady = Commands.sequence(
            Commands.waitUntil(() -> shooter.isAtSpeed() && isAimedAtTarget()),
            Commands.parallel(
                kicker.feed(),
                Commands.waitUntil(kicker::isReadyToFeed).andThen(indexer.feed()))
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
