package frc.robot.subsystems;

import frc.robot.CANBuses;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Shooter flywheel: 4 Kraken X60 in two gearboxes, speed set from the distance to the HUB.
 * See docs/robot-spec.md, "Mechanism: Shooter".
 */
public class Shooter extends SubsystemBase {

    public static final class Constants {
        private Constants() {}

        // ---- CAN ----
        public static final int kLeaderId = 40;
        public static final int kGearboxAFollowerId = 41; // aligned with the leader
        public static final int kGearboxBFollowerAId = 42; // opposed (gearbox mounted inverted)
        public static final int kGearboxBFollowerBId = 43; // opposed

        // TODO(hardware): verify the leader direction (positive = shoots out the back); flip if not.
        public static final InvertedValue kLeaderInverted = InvertedValue.CounterClockwise_Positive;

        /**
         * Motor : wheel. 40t on the motor driving 34t, then an 18:18 pulley, so the wheels turn 1.18x motor speed.
         * The 1 in backspin sushi wheels are geared off the same gearbox (30 -> 20, 1.5x the shooter shaft).
         */
        public static final double kGearRatio = 34.0 / 40.0;
        public static final double kWheelDiameterMeters = 0.0762; // 3 in

        // ---- Current limits (spec: placeholders) ----
        public static final double kStatorLimitAmps = 80.0;
        public static final double kSupplyLimitAmps = 50.0;

        // ---- Velocity gains (TODO(hardware): placeholders, tune on the robot; units are volts per rps) ----
        public static final double kS = 0.37; // measured: 0.25 ran ~40 rpm under target at 2000 and ~35 at 2500 rpm
        public static final double kVVoltsPerRps = 0.12 * kGearRatio; // per wheel rps: ~12 V at 100 motor rps
        public static final double kP = 0.1;

        // ---- Distance (m) -> flywheel rpm table (spec placeholders, tune on the robot) ----
        public static final double[][] kDistanceToRpm = {
            {1.5, 2500.0},
            {2.5, 2650.0}, // measured 2026-12-27 with the indexer at 25%
            {3.5, 2950.0}, // measured 2026-12-27
            {4.5, 3300.0}, // ESTIMATE from the 2.5 and 3.5 m results, not tested (workshop roof too low)
            {5.5, 3600.0}, // ESTIMATE, not tested
        };
        /** Clamped (not extrapolated) outside the table. */
        public static final InterpolatingDoubleTreeMap kRpmTable = buildTable();

        private static InterpolatingDoubleTreeMap buildTable() {
            InterpolatingDoubleTreeMap map = new InterpolatingDoubleTreeMap();
            for (double[] row : kDistanceToRpm) {
                map.put(row[0], row[1]);
            }
            return map;
        }

        // ---- At speed ----
        public static final double kToleranceFraction = 0.03;
        public static final double kMinToleranceRpm = 50.0;
        /**
         * Pre-spin speed while the robot is in our ALLIANCE ZONE and R2 is not held, so spinning up to the
         * shot speed doesn't start from 0 and cause a big current spike. TODO(tune): placeholder.
         */
        public static final double kIdleRpm = 2000.0;
        public static final double kAtSpeedDebounceSeconds = 0.1;
        /**
         * Once at speed, stay "at speed" until the error passes this wider band, so feeding doesn't stutter when
         * FUEL loads the flywheel or the speed ripples. TODO(tune): tighten once the shooter gains are tuned.
         */
        public static final double kHoldToleranceFraction = 0.15;
        public static final double kHoldMinToleranceRpm = 300.0;
        /** A target change bigger than this must reach the tight tolerance again before feeding. */
        public static final double kNewTargetRpm = 200.0;

        /** Dashboard entry for distance-table tuning: 0 = use the table, above 0 = shoot at this speed. */
        public static final String kTuningRpmKey = "Tuning/Shooter RPM";
        public static final double kMaxTuningRpm = 6000.0;

        // ---- Simulation ----
        // TODO(hardware): inertia is a guess for a 3 in wheel stack.
        public static final double kSimInertiaKgM2 = 0.004;
        public static final double kSimPeriodSeconds = 0.020;
    }

    private enum State {
        IDLE, SPINNING_UP, READY
    }

    private final TalonFX m_leader = new TalonFX(Constants.kLeaderId, CANBuses.kSystems);
    private final TalonFX m_followerA = new TalonFX(Constants.kGearboxAFollowerId, CANBuses.kSystems);
    private final TalonFX m_followerB1 = new TalonFX(Constants.kGearboxBFollowerAId, CANBuses.kSystems);
    private final TalonFX m_followerB2 = new TalonFX(Constants.kGearboxBFollowerBId, CANBuses.kSystems);

    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private final NeutralOut m_neutralRequest = new NeutralOut();

    private final StatusSignal<AngularVelocity> m_velocity = m_leader.getVelocity();
    private final StatusSignal<Current> m_statorCurrent = m_leader.getStatorCurrent();

    private final DoubleSupplier m_distanceToHubMeters;
    private final BooleanSupplier m_inAllianceZone;
    /** The current target is a shot speed, not idle or stop. */
    private boolean m_atShotSpeedTarget = false;
    private final Debouncer m_atSpeedDebouncer =
        new Debouncer(Constants.kAtSpeedDebounceSeconds, Debouncer.DebounceType.kRising);

    private double m_targetRpm = 0.0;
    // True while a spin/stop command owns the setpoint. When false, periodic() applies idle/stop itself, so the
    // shooter follows the ALLIANCE ZONE rule even inside an auto (where the default command never runs).
    private boolean m_commanded = false;
    private double m_measuredRpm = 0.0;
    private double m_distanceMeters = 0.0;
    private boolean m_atSpeed = false;
    private State m_state = State.IDLE;

    // ---- Simulation ----
    private final TalonFXSimState m_leaderSim = m_leader.getSimState();
    private final TalonFXSimState m_followerASim = m_followerA.getSimState();
    private final TalonFXSimState m_followerB1Sim = m_followerB1.getSimState();
    private final TalonFXSimState m_followerB2Sim = m_followerB2.getSimState();
    private FlywheelSim m_flywheelSim;

    public Shooter(DoubleSupplier distanceToHubMeters, BooleanSupplier inAllianceZone) {
        m_inAllianceZone = inAllianceZone;
        m_distanceToHubMeters = distanceToHubMeters;

        TalonFXConfiguration cfg = new TalonFXConfiguration();
        // Coast: let the heavy flywheel spin down on its own (braking it wastes energy and stresses the gearboxes).
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        cfg.MotorOutput.Inverted = Constants.kLeaderInverted;
        // Position/velocity in flywheel rotations (rps).
        cfg.Feedback.SensorToMechanismRatio = Constants.kGearRatio;
        cfg.CurrentLimits.StatorCurrentLimit = Constants.kStatorLimitAmps;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = Constants.kSupplyLimitAmps;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        cfg.Slot0.kS = Constants.kS;
        cfg.Slot0.kV = Constants.kVVoltsPerRps;
        cfg.Slot0.kP = Constants.kP;
        applyWithRetries(m_leader, cfg);
        applyWithRetries(m_followerA, cfg);
        applyWithRetries(m_followerB1, cfg);
        applyWithRetries(m_followerB2, cfg);

        m_followerA.setControl(new Follower(Constants.kLeaderId, MotorAlignmentValue.Aligned));
        m_followerB1.setControl(new Follower(Constants.kLeaderId, MotorAlignmentValue.Opposed));
        m_followerB2.setControl(new Follower(Constants.kLeaderId, MotorAlignmentValue.Opposed));

        BaseStatusSignal.setUpdateFrequencyForAll(50, m_velocity, m_statorCurrent);

        if (RobotBase.isSimulation()) {
            DCMotor motors = DCMotor.getKrakenX60Foc(4);
            m_flywheelSim = new FlywheelSim(
                LinearSystemId.createFlywheelSystem(motors, Constants.kSimInertiaKgM2, Constants.kGearRatio),
                motors);
        }

        SmartDashboard.putNumber(Constants.kTuningRpmKey, 0.0);

        setDefaultCommand(idleOrStop());
    }

    /** Table speed for the current distance, unless a tuning speed is typed on the dashboard (never on FMS). */
    private double shotRpm() {
        double tuning = SmartDashboard.getNumber(Constants.kTuningRpmKey, 0.0);
        if (tuning > 0.0 && !DriverStation.isFMSAttached()) {
            return Math.min(tuning, Constants.kMaxTuningRpm);
        }
        return Constants.kRpmTable.get(m_distanceToHubMeters.getAsDouble());
    }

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

    // ------------------------------------------------------------------ commands

    /**
     * Spin to the table speed for the current distance to the HUB, re-evaluated every loop. When it ends it drops
     * to idle/stop itself, because inside an auto the default command can't run.
     */
    public Command spinUpForDistance() {
        return owned(runEnd(() -> setShotRpm(),
                this::setIdleOrStop))
            .withName("Shooter.spinUpForDistance");
    }

    /** Table speed while {@code spinUp} is true, idle/stop otherwise (saves battery on the long drive back). */
    public Command spinUpForDistanceWhen(BooleanSupplier spinUp) {
        return owned(runEnd(() -> {
            if (spinUp.getAsBoolean()) {
                setShotRpm();
            } else {
                setIdleOrStop();
            }
        }, this::setIdleOrStop)).withName("Shooter.spinUpForDistanceWhen");
    }

    /** Stop (coast down). Default command. */
    public Command stop() {
        return owned(run(() -> {
            m_atShotSpeedTarget = false;
            setTargetRpm(0.0);
        })).withName("Shooter.stop");
    }

    /** Marks the setpoint as owned by {@code command} while it runs (see m_commanded). */
    private Command owned(Command command) {
        return command.beforeStarting(() -> m_commanded = true).finallyDo(() -> m_commanded = false);
    }

    /** Default: pre-spin at idle speed inside our ALLIANCE ZONE, otherwise stop. */
    public Command idleOrStop() {
        return run(this::setIdleOrStop).withName("Shooter.idleOrStop");
    }

    private void setIdleOrStop() {
        m_atShotSpeedTarget = false;
        setTargetRpm(m_inAllianceZone.getAsBoolean() ? Constants.kIdleRpm : 0.0);
    }

    private void setShotRpm() {
        setTargetRpm(shotRpm()); // clears m_atSpeed first when coming from idle
        m_atShotSpeedTarget = true;
    }

    private void setTargetRpm(double rpm) {
        if (Math.abs(rpm - m_targetRpm) > Constants.kNewTargetRpm) {
            m_atSpeed = m_atSpeedDebouncer.calculate(false);
        }
        m_targetRpm = rpm;
        if (rpm <= 0.0) {
            m_leader.setControl(m_neutralRequest);
        } else {
            m_leader.setControl(m_velocityRequest.withVelocity(rpm / 60.0));
        }
    }

    /** Shooter wheel surface speed at the current target RPM, m/s. */
    public double getTargetSurfaceSpeedMps() {
        return m_targetRpm / 60.0 * Math.PI * Constants.kWheelDiameterMeters;
    }

    /**
     * True when within tolerance of the shot speed for the debounce time. Never true at idle speed: otherwise the
     * indexer and kicker start for a moment when R2 is pressed, before the target changes (seen on the robot).
     */
    public boolean isAtSpeed() {
        return m_atSpeed && m_atShotSpeedTarget;
    }

    // ------------------------------------------------------------------ periodic

    @Override
    public void periodic() {
        if (!m_commanded) {
            // No spin command: idle in our ALLIANCE ZONE, stop elsewhere. Runs before commands each loop, so a
            // spin command starting this loop still wins.
            setIdleOrStop();
        }
        BaseStatusSignal.refreshAll(m_velocity, m_statorCurrent);
        m_measuredRpm = m_velocity.getValueAsDouble() * 60.0;
        m_distanceMeters = m_distanceToHubMeters.getAsDouble();

        // Hysteresis: tight band (debounced) to become ready, wider band to stay ready.
        double toleranceRpm = m_atSpeed
            ? Math.max(Constants.kHoldToleranceFraction * m_targetRpm, Constants.kHoldMinToleranceRpm)
            : Math.max(Constants.kToleranceFraction * m_targetRpm, Constants.kMinToleranceRpm);
        boolean within = m_targetRpm > 0.0 && Math.abs(m_measuredRpm - m_targetRpm) <= toleranceRpm;
        if (!m_atSpeed) {
            m_atSpeed = m_atSpeedDebouncer.calculate(within);
        } else if (!within) {
            m_atSpeed = m_atSpeedDebouncer.calculate(false);
        }

        m_state = m_targetRpm <= 0.0 ? State.IDLE : (m_atSpeed ? State.READY : State.SPINNING_UP);

        SmartDashboard.putNumber("Shooter/Target RPM", m_targetRpm);
        SmartDashboard.putNumber("Shooter/Measured RPM", m_measuredRpm);
        SmartDashboard.putNumber("Shooter/Distance To Hub (m)", m_distanceMeters);
        SmartDashboard.putBoolean("Shooter/At Speed", m_atSpeed);
        SmartDashboard.putNumber("Shooter/Leader Stator Current (A)", m_statorCurrent.getValueAsDouble());
        SmartDashboard.putString("Shooter/State", m_state.name());
    }

    @Override
    public void simulationPeriodic() {
        double batteryVolts = RoboRioSim.getVInVoltage();
        m_leaderSim.setSupplyVoltage(batteryVolts);
        m_followerASim.setSupplyVoltage(batteryVolts);
        m_followerB1Sim.setSupplyVoltage(batteryVolts);
        m_followerB2Sim.setSupplyVoltage(batteryVolts);

        m_flywheelSim.setInputVoltage(m_leaderSim.getMotorVoltage());
        m_flywheelSim.update(Constants.kSimPeriodSeconds);

        // Rotor units = mechanism units * gear ratio.
        double rotorRps = m_flywheelSim.getAngularVelocityRadPerSec() / (2.0 * Math.PI) * Constants.kGearRatio;
        double rotorDelta = rotorRps * Constants.kSimPeriodSeconds;
        m_leaderSim.setRotorVelocity(rotorRps);
        m_leaderSim.addRotorPosition(rotorDelta);
        m_followerASim.setRotorVelocity(rotorRps);
        m_followerASim.addRotorPosition(rotorDelta);
        m_followerB1Sim.setRotorVelocity(-rotorRps);
        m_followerB1Sim.addRotorPosition(-rotorDelta);
        m_followerB2Sim.setRotorVelocity(-rotorRps);
        m_followerB2Sim.addRotorPosition(-rotorDelta);
    }
}
