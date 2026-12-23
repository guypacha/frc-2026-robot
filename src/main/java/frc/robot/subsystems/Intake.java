package frc.robot.subsystems;

import frc.robot.CANBuses;
import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.generated.TunerConstants;

/**
 * FUEL intake: two roller motors on a rack-and-pinion extension.
 * See docs/robot-spec.md, "Mechanism: Intake".
 *
 * NOTE: written without being able to compile (offline); verify with ./gradlew build.
 */
public class Intake extends SubsystemBase {

    public static final class Constants {
        private Constants() {}

        // ---- CAN / DIO ----
        public static final int kRollerLeaderId = 50;
        public static final int kRollerFollowerId = 51;
        public static final int kExtensionId = 55;
        public static final int kStowedSwitchDio = 5;
        /** Team measured: the DIO reads true when the stowed switch is pressed. */
        public static final boolean kStowedSwitchPressedReads = true;
        /**
         * TODO(hardware): false while the switch doesn't work. Then the intake trusts the motor encoder: it MUST be
         * closed when the robot code starts, a soft limit stops it at 0 and there is no homing. Set back to true
         * once "Intake/Stowed Switch Pressed" follows the switch.
         */
        public static final boolean kStowedSwitchInstalled = false;

        // ---- Extension geometry ----
        public static final double kExtensionGearRatio = 5.0 * 42.0 / 18.0; // motor : pinion (MAXPlanetary 5:1, then 18t -> 42t)
        public static final double kPinionPitchDiameterMeters = 0.09144; // 36T, 10 DP = 3.6 in
        public static final double kPinionPitchRadiusMeters = kPinionPitchDiameterMeters / 2.0;
        /** Motor rotations per meter of travel is this value; used as SensorToMechanismRatio (position in meters). */
        public static final double kExtensionRotorRotationsPerMeter =
            kExtensionGearRatio / (Math.PI * kPinionPitchDiameterMeters);

        // ---- Extension positions ----
        public static final double kStowPositionMeters = 0.0;
        public static final double kIntakePositionMeters = 0.325;
        public static final double kMidPositionMeters = 0.1625;
        public static final double kForwardSoftLimitMeters = 0.33;
        public static final double kTravelMeters = 0.335;
        public static final double kStowedToleranceMeters = 0.01;
        /** Without the switch, hold this far out from the closed hard stop so the motor doesn't push into it. */
        public static final double kNoSwitchHoldMeters = 0.005;

        // ---- Extension Motion Magic (TODO(hardware): all placeholders, tune on robot) ----
        public static final double kExtensionKs = 0.15;
        public static final double kExtensionKv = 4.9; // V per (m/s): 12 V / ~2.46 m/s free speed
        public static final double kExtensionKa = 0.0;
        public static final double kExtensionKp = 40.0; // V per m
        public static final double kExtensionKi = 0.0;
        public static final double kExtensionKd = 0.0;
        // Negative: the mounting slope pulls the extension OUT. TODO(hardware): tune; slope angle TBD.
        public static final double kExtensionKg = -0.2;
        public static final double kExtensionCruiseVelocityMps = 1.0; // slow for first tests; max is ~2.4
        public static final double kExtensionAccelerationMps2 = 5.0;
        public static final double kExtensionJerkMps3 = 50.0;
        public static final double kExtensionStatorLimitAmps = 30.0; // low for first tests

        /** Voltage applied while creeping inward to find the stowed switch. */
        public static final double kHomingVolts = -1.5;

        // ---- Rollers ----
        // TODO(hardware): 30:14 only reaches ~6.2 m/s; 2x robot speed needs <= 1.39:1.
        public static final double kRollerGearRatio = 30.0 / 14.0; // motor : roller (14t -> 30t)
        public static final double kRollerDiameterMeters = 0.042;
        public static final double kRollerRotorRotationsPerMeter =
            kRollerGearRatio / (Math.PI * kRollerDiameterMeters);
        public static final double kKrakenFreeSpeedRps = 100.0;
        public static final double kRollerUsableFraction = 0.9;
        public static final double kRollerMaxSurfaceSpeedMps =
            kKrakenFreeSpeedRps * Math.PI * kRollerDiameterMeters / kRollerGearRatio;
        /** Requested surface speed: 2x robot top speed (m/s). */
        public static final double kRollerRequestedSpeedMps =
            2.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
        /** Speed magnitude for intaking and dumping (clamped to what the motor can reach). */
        public static final double kRollerSpeedMps =
            Math.min(kRollerRequestedSpeedMps, kRollerMaxSurfaceSpeedMps * kRollerUsableFraction);
        public static final double kRollerIntakeSpeedMps = kRollerSpeedMps;
        public static final double kRollerDumpSpeedMps = -kRollerSpeedMps;

        // TODO(hardware): placeholder velocity gains.
        public static final double kRollerKv = 12.0 / kRollerMaxSurfaceSpeedMps; // V per (m/s)
        public static final double kRollerKp = 0.3; // V per (m/s)
        public static final double kRollerStatorLimitAmps = 60.0;
        public static final double kRollerSupplyLimitAmps = 40.0;

        // ---- Simulation ----
        // TODO(hardware): carriage mass is a guess. Slope angle TBD, so gravity is not simulated.
        public static final double kSimCarriageMassKg = 3.0;
        public static final double kSimMaxHeightMeters = 0.335;
        public static final double kSimSwitchPressedMeters = 0.002;
        // TODO(hardware): roller inertia is a guess.
        public static final double kSimRollerInertiaKgM2 = 0.001;

        // ---- Visualization (Mechanism2d, side view, meters) ----
        public static final double kVizWidthMeters = 1.0;
        public static final double kVizHeightMeters = 0.5;
        /** Where the extension starts inside the frame, and its length when stowed. */
        public static final double kVizRootXMeters = 0.25;
        public static final double kVizRootYMeters = 0.15;
        public static final double kVizStowedLengthMeters = 0.15;
        public static final double kVizRollerRadiusMeters = kRollerDiameterMeters / 2.0;
        // TODO(hardware): drawn flat; tilt it once the slope angle is known.
        public static final double kVizSlopeDegrees = 0.0;
    }

    private enum State {
        STOWED, HOMING, STOWING, INTAKING, DUMPING
    }

    // ---- Hardware ----
    private final TalonFX m_rollerLeader = new TalonFX(Constants.kRollerLeaderId, CANBuses.kSystems);
    private final TalonFX m_rollerFollower = new TalonFX(Constants.kRollerFollowerId, CANBuses.kSystems);
    private final TalonFX m_extension = new TalonFX(Constants.kExtensionId, CANBuses.kSystems);
    private final DigitalInput m_stowedSwitch = new DigitalInput(Constants.kStowedSwitchDio);

    // ---- Control requests (reused) ----
    private final MotionMagicVoltage m_extensionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private final NeutralOut m_neutralRequest = new NeutralOut();
    private final VoltageOut m_homingRequest = new VoltageOut(0).withEnableFOC(true);
    private final VelocityVoltage m_rollerVelocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private final VoltageOut m_rollerStopRequest = new VoltageOut(0);

    // ---- Status signals ----
    private final StatusSignal<Angle> m_extensionPosition = m_extension.getPosition();
    private final StatusSignal<AngularVelocity> m_extensionVelocity = m_extension.getVelocity();
    private final StatusSignal<AngularVelocity> m_rollerVelocity = m_rollerLeader.getVelocity();

    // ---- State ----
    private double m_extensionPositionMeters = 0.0;
    private double m_extensionTargetMeters = 0.0;
    private double m_rollerVelocityMps = 0.0;
    private double m_rollerTargetMps = 0.0;
    private double m_lastRollerTargetMps = 0.0; // direction memory for stow()
    private boolean m_lastSwitchPressed = false;
    private State m_state = State.STOWED;

    // ---- Visualization ----
    private final Mechanism2d m_mechanism =
        new Mechanism2d(Constants.kVizWidthMeters, Constants.kVizHeightMeters);
    private final MechanismLigament2d m_extensionLigament;
    private final MechanismLigament2d m_rollerLigament;
    private double m_rollerVizAngleDeg = 0.0;

    // ---- Simulation ----
    private final TalonFXSimState m_extensionSim = m_extension.getSimState();
    private final TalonFXSimState m_rollerLeaderSim = m_rollerLeader.getSimState();
    private final TalonFXSimState m_rollerFollowerSim = m_rollerFollower.getSimState();
    private ElevatorSim m_elevatorSim;
    private FlywheelSim m_rollerSim;
    private DIOSim m_switchSim;

    public Intake() {
        configureExtension();
        configureRollers();

        if (Constants.kRollerRequestedSpeedMps > Constants.kRollerMaxSurfaceSpeedMps * Constants.kRollerUsableFraction) {
            DriverStation.reportWarning(
                String.format(
                    "Intake roller target %.2f m/s is not reachable with a %.2f:1 reduction; clamped to %.2f m/s.",
                    Constants.kRollerRequestedSpeedMps, Constants.kRollerGearRatio, Constants.kRollerSpeedMps),
                false);
        }

        BaseStatusSignal.setUpdateFrequencyForAll(100, m_extensionPosition, m_extensionVelocity, m_rollerVelocity);

        if (RobotBase.isSimulation()) {
            m_elevatorSim = new ElevatorSim(
                DCMotor.getKrakenX60Foc(1),
                Constants.kExtensionGearRatio,
                Constants.kSimCarriageMassKg,
                Constants.kPinionPitchRadiusMeters,
                0.0,
                Constants.kSimMaxHeightMeters,
                false, // TODO(hardware): simulate the slope once its angle is known
                0.0);
            m_rollerSim = new FlywheelSim(
                LinearSystemId.createFlywheelSystem(
                    DCMotor.getKrakenX60Foc(2), Constants.kSimRollerInertiaKgM2, Constants.kRollerGearRatio),
                DCMotor.getKrakenX60Foc(2));
            m_switchSim = new DIOSim(m_stowedSwitch);
            // Match the extension motor inversion so the simulated sensor counts the same way as the robot.
            m_extensionSim.Orientation = ChassisReference.Clockwise_Positive;
            m_rollerLeaderSim.Orientation = ChassisReference.CounterClockwise_Positive;
            m_rollerFollowerSim.Orientation = ChassisReference.Clockwise_Positive; // opposed to the leader
            m_switchSim.setValue(Constants.kStowedSwitchPressedReads); // pressed at 0 m
        }

        MechanismRoot2d root = m_mechanism.getRoot(
            "IntakeRoot", Constants.kVizRootXMeters, Constants.kVizRootYMeters);
        m_extensionLigament = root.append(new MechanismLigament2d(
            "Extension", Constants.kVizStowedLengthMeters, -Constants.kVizSlopeDegrees,
            8, new Color8Bit(Color.kOrange)));
        // A short spoke at the end of the extension that spins with the rollers.
        m_rollerLigament = m_extensionLigament.append(new MechanismLigament2d(
            "Roller", Constants.kVizRollerRadiusMeters * 2.0, 90, 6, new Color8Bit(Color.kGray)));
        SmartDashboard.putData("Intake/Mechanism", m_mechanism);

        // Assume stowed at boot.
        m_extension.setPosition(0.0);

        setDefaultCommand(stow());
    }

    // ------------------------------------------------------------------ config

    private static void applyWithRetries(TalonFX motor, TalonFXConfiguration config) {
        StatusCode status = StatusCode.StatusCodeNotInitialized;
        for (int i = 0; i < 5; i++) {
            status = motor.getConfigurator().apply(config);
            if (status.isOK()) {
                return;
            }
        }
        DriverStation.reportError(
            "Failed to configure TalonFX " + motor.getDeviceID() + ": " + status.toString(), false);
    }

    private void configureExtension() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        // Brake: hold the extension where it is (it sits on a slope that pulls it outward).
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        // Verified on the robot (2026-12-22): pulling the intake out read negative with CounterClockwise, so flipped.
        cfg.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        cfg.Feedback.SensorToMechanismRatio = Constants.kExtensionRotorRotationsPerMeter;
        cfg.CurrentLimits.StatorCurrentLimit = Constants.kExtensionStatorLimitAmps;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = Constants.kForwardSoftLimitMeters;
        // Reverse is limited by the DIO switch via withLimitReverseMotion(); without a switch, by a soft limit at 0.
        cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = !Constants.kStowedSwitchInstalled;
        cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = Constants.kStowPositionMeters;
        cfg.Slot0.kS = Constants.kExtensionKs;
        cfg.Slot0.kV = Constants.kExtensionKv;
        cfg.Slot0.kA = Constants.kExtensionKa;
        cfg.Slot0.kP = Constants.kExtensionKp;
        cfg.Slot0.kI = Constants.kExtensionKi;
        cfg.Slot0.kD = Constants.kExtensionKd;
        cfg.Slot0.kG = Constants.kExtensionKg;
        cfg.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        cfg.MotionMagic.MotionMagicCruiseVelocity = Constants.kExtensionCruiseVelocityMps;
        cfg.MotionMagic.MotionMagicAcceleration = Constants.kExtensionAccelerationMps2;
        cfg.MotionMagic.MotionMagicJerk = Constants.kExtensionJerkMps3;
        applyWithRetries(m_extension, cfg);
    }

    private void configureRollers() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        // Coast: rollers just spin down; no need to stop them hard.
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        // Set on the robot (2026-12-22) so R1 pulls FUEL in and L1 pushes it out.
        cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        cfg.Feedback.SensorToMechanismRatio = Constants.kRollerRotorRotationsPerMeter;
        cfg.CurrentLimits.StatorCurrentLimit = Constants.kRollerStatorLimitAmps;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = Constants.kRollerSupplyLimitAmps;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        cfg.Slot0.kV = Constants.kRollerKv;
        cfg.Slot0.kP = Constants.kRollerKp;
        applyWithRetries(m_rollerLeader, cfg);
        applyWithRetries(m_rollerFollower, cfg);
        m_rollerFollower.setControl(new Follower(Constants.kRollerLeaderId, MotorAlignmentValue.Opposed));
    }

    // ------------------------------------------------------------------ sensors

    /**
     * Stowed limit switch on DIO 5. The team measured that the input reads true when pressed
     * ({@link Constants#kStowedSwitchPressedReads}).
     */
    public boolean isStowedSwitchPressed() {
        return m_stowedSwitch.get() == Constants.kStowedSwitchPressedReads;
    }

    /** The switch as used for control: never "pressed" while it is marked as not installed. */
    private boolean switchStops() {
        return Constants.kStowedSwitchInstalled && isStowedSwitchPressed();
    }

    /** True only while the intake command is active and the rollers are commanded inward. */
    public boolean isIntaking() {
        return m_state == State.INTAKING && m_rollerTargetMps > 0.0;
    }

    /** True only while the dump command is active and the rollers are running outward. */
    public boolean isDumping() {
        return m_state == State.DUMPING && m_rollerTargetMps < 0.0;
    }

    // ------------------------------------------------------------------ commands

    /** Extend and run the rollers inward once past mid-travel. */
    public Command intake() {
        return runEnd(() -> {
            m_lastRollerTargetMps = Constants.kRollerIntakeSpeedMps;
            driveExtended(Constants.kRollerIntakeSpeedMps, State.INTAKING);
        }, this::startRetract).withName("Intake.intake");
    }

    /** Extend and run the rollers outward once past mid-travel. */
    public Command dump() {
        return runEnd(() -> {
            m_lastRollerTargetMps = Constants.kRollerDumpSpeedMps;
            driveExtended(Constants.kRollerDumpSpeedMps, State.DUMPING);
        }, this::startRetract).withName("Intake.dump");
    }

    /**
     * Retract to 0 m. Rollers keep their last direction until the extension passes mid-travel
     * inward, then stop. Homes against the stowed switch if needed. Default command.
     */
    public Command stow() {
        return run(this::driveStow).withName("Intake.stow");
    }

    /**
     * When intake/dump ends: stop the rollers and start retracting. In teleop the stow default command takes
     * over right away (and homes on the switch). Inside an auto, which holds this subsystem so the default
     * can't run, this keeps the rollers and extension from staying on until the next stow.
     */
    private void startRetract() {
        m_lastRollerTargetMps = 0.0;
        setRollers(0.0);
        m_state = State.STOWING;
        m_extensionTargetMeters = Constants.kStowedSwitchInstalled
            ? Constants.kStowPositionMeters : Constants.kNoSwitchHoldMeters;
        setExtensionPosition(m_extensionTargetMeters);
    }

    private void driveExtended(double rollerSpeedMps, State state) {
        m_state = state;
        m_extensionTargetMeters = Constants.kIntakePositionMeters;
        setExtensionPosition(m_extensionTargetMeters);
        setRollers(m_extensionPositionMeters > Constants.kMidPositionMeters ? rollerSpeedMps : 0.0);
    }

    private void driveStow() {
        m_extensionTargetMeters = Constants.kStowPositionMeters;

        if (m_extensionPositionMeters > Constants.kMidPositionMeters) {
            setRollers(m_lastRollerTargetMps);
        } else {
            m_lastRollerTargetMps = 0.0;
            setRollers(0.0);
        }

        if (!Constants.kStowedSwitchInstalled) {
            // No switch: hold 0 m with the motor (the slope pulls the intake out), no homing.
            m_state = m_extensionPositionMeters < Constants.kStowedToleranceMeters ? State.STOWED : State.STOWING;
            m_extensionTargetMeters = Constants.kNoSwitchHoldMeters;
            setExtensionPosition(m_extensionTargetMeters);
            return;
        }

        boolean switchPressed = isStowedSwitchPressed();
        if (m_extensionPositionMeters < Constants.kStowedToleranceMeters && !switchPressed) {
            // At ~0 m but the switch has not triggered: creep inward until it does.
            m_state = State.HOMING;
            m_extension.setControl(
                m_homingRequest.withOutput(Constants.kHomingVolts).withLimitReverseMotion(switchPressed));
        } else if (switchPressed && m_extensionPositionMeters < Constants.kStowedToleranceMeters) {
            // Resting on the switch: let brake mode hold it. Holding with Motion Magic here would fight
            // the reverse limit (kG is negative because the slope pulls the extension out) and chatter.
            m_state = State.STOWED;
            m_extension.setControl(m_neutralRequest);
        } else {
            m_state = State.STOWING;
            setExtensionPosition(Constants.kStowPositionMeters);
        }
    }

    private void setExtensionPosition(double meters) {
        m_extension.setControl(
            m_extensionRequest.withPosition(meters).withLimitReverseMotion(switchStops()));
    }

    private void setRollers(double surfaceSpeedMps) {
        m_rollerTargetMps = surfaceSpeedMps;
        if (surfaceSpeedMps == 0.0) {
            m_rollerLeader.setControl(m_rollerStopRequest.withOutput(0.0));
        } else {
            m_rollerLeader.setControl(m_rollerVelocityRequest.withVelocity(surfaceSpeedMps));
        }
    }

    // ------------------------------------------------------------------ periodic

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(m_extensionPosition, m_extensionVelocity, m_rollerVelocity);
        m_extensionPositionMeters = m_extensionPosition.getValueAsDouble();
        m_rollerVelocityMps = m_rollerVelocity.getValueAsDouble();

        // Re-zero on the rising edge of the stowed switch only.
        boolean switchPressed = isStowedSwitchPressed();
        if (Constants.kStowedSwitchInstalled && switchPressed && !m_lastSwitchPressed) {
            m_extension.setPosition(0.0);
            m_extensionPositionMeters = 0.0;
        }
        m_lastSwitchPressed = switchPressed;

        SmartDashboard.putNumber("Intake/Extension Position (m)", m_extensionPositionMeters);
        SmartDashboard.putNumber("Intake/Extension Velocity (mps)", m_extensionVelocity.getValueAsDouble());
        SmartDashboard.putNumber("Intake/Extension Target (m)", m_extensionTargetMeters);
        SmartDashboard.putNumber("Intake/Roller Velocity (mps)", m_rollerVelocityMps);
        SmartDashboard.putNumber("Intake/Roller Target (mps)", m_rollerTargetMps);
        SmartDashboard.putBoolean("Intake/Stowed Switch Pressed", switchPressed);
        SmartDashboard.putString("Intake/State", m_state.name());

        updateVisualization();
    }

    /** Extension length follows the measured position; the roller spoke spins at the measured speed. */
    private void updateVisualization() {
        m_extensionLigament.setLength(Constants.kVizStowedLengthMeters + m_extensionPositionMeters);
        // Surface speed (m/s) -> roller angular speed (deg/s), slowed 10x so the spin is visible.
        double degPerSec = Math.toDegrees(m_rollerVelocityMps / Constants.kVizRollerRadiusMeters) / 10.0;
        m_rollerVizAngleDeg = (m_rollerVizAngleDeg + degPerSec * 0.020) % 360.0;
        m_rollerLigament.setAngle(m_rollerVizAngleDeg);
        Color roller = m_rollerTargetMps > 0 ? Color.kGreen : m_rollerTargetMps < 0 ? Color.kRed : Color.kGray;
        m_rollerLigament.setColor(new Color8Bit(roller));
    }

    @Override
    public void simulationPeriodic() {
        double batteryVolts = RoboRioSim.getVInVoltage();
        m_extensionSim.setSupplyVoltage(batteryVolts);
        m_rollerLeaderSim.setSupplyVoltage(batteryVolts);
        m_rollerFollowerSim.setSupplyVoltage(batteryVolts);

        // Extension: motor voltage -> ElevatorSim -> rotor state (rotor units = mechanism * ratio).
        m_elevatorSim.setInput(m_extensionSim.getMotorVoltage());
        m_elevatorSim.update(0.020);
        double posMeters = m_elevatorSim.getPositionMeters();
        double velMps = m_elevatorSim.getVelocityMetersPerSecond();
        m_extensionSim.setRawRotorPosition(posMeters * Constants.kExtensionRotorRotationsPerMeter);
        m_extensionSim.setRotorVelocity(velMps * Constants.kExtensionRotorRotationsPerMeter);

        // Stowed switch: pressed (false) at or below ~0 m.
        boolean pressed = posMeters <= Constants.kSimSwitchPressedMeters;
        m_switchSim.setValue(pressed == Constants.kStowedSwitchPressedReads);

        // Rollers: leader voltage drives both motors.
        m_rollerSim.setInput(m_rollerLeaderSim.getMotorVoltage());
        m_rollerSim.update(0.020);
        // Mechanism angular velocity (rad/s) -> surface speed (m/s) -> rotor rps.
        double surfaceMps = m_rollerSim.getAngularVelocityRadPerSec() * (Constants.kRollerDiameterMeters / 2.0);
        double rotorRps = surfaceMps * Constants.kRollerRotorRotationsPerMeter;
        m_rollerLeaderSim.setRotorVelocity(rotorRps);
        m_rollerLeaderSim.addRotorPosition(rotorRps * 0.020);
        m_rollerFollowerSim.setRotorVelocity(-rotorRps);
        m_rollerFollowerSim.addRotorPosition(-rotorRps * 0.020);
    }
}
