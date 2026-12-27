package frc.robot.subsystems;

import frc.robot.CANBuses;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Kicker: a roller that feeds FUEL from the indexer into the shooter, velocity controlled
 * at a fixed speed.
 * See docs/robot-spec.md, "Mechanism: Kicker".
 */
public class Kicker extends SubsystemBase {

    public static final class Constants {
        private Constants() {}

        public static final int kMotorId = 35;
        public static final double kGearRatio = 36.0 / 18.0; // motor : kicker roller (18t -> 36t)

        public static final double kWheelDiameterMeters = 0.0508; // 2 in
        /**
         * Roller speed while shooting, the same for every shot. Measured 2026-12-27: at full power the roller was still
         * speeding up during a volley (1500 -> 2300 rpm) and followed the battery, and faster rollers threw FUEL farther.
         */
        public static final double kFeedRpm = 1800.0;
        /** Ready to feed at this fraction of the target speed. */
        public static final double kReadyFraction = 0.92;
        /** Feed anyway after this long, so a loaded or worn roller can't block shooting. */
        public static final double kReadyTimeoutSeconds = 0.75;

        public static final double kMotorFreeSpeedRps = 100.0; // Kraken X60 FOC free speed (approx.)
        public static final double kUsableFraction = 0.9;
        /** Max kicker wheel surface speed at free speed, m/s (about 8.0 at 2:1). */
        public static final double kMaxSurfaceSpeedMps =
            kMotorFreeSpeedRps * Math.PI * kWheelDiameterMeters / kGearRatio;
        /** Highest surface speed we will command, m/s. */
        public static final double kMaxCommandSurfaceSpeedMps = kUsableFraction * kMaxSurfaceSpeedMps;
        /** Surface speed backwards while the intake dumps (L1), to help eject FUEL. TODO(tune) */
        public static final double kDumpSurfaceSpeedMps = 2.0;
        /** When the requested speed is out of reach, run flat out (user's rule). */
        public static final double kFullSpeedVolts = 12.0;

        // TODO(hardware): placeholder Slot0 gains, tune on the robot. Units: volts per (m/s).
        public static final double kS = 0.8; // 0.1 ran about 1640 rpm at a 1800 rpm target (2026-12-27)
        public static final double kV = 12.0 / kMaxSurfaceSpeedMps;
        public static final double kP = 0.2;

        // TODO(hardware): current limits are placeholders.
        public static final double kStatorLimitAmps = 60.0;
        public static final double kSupplyLimitAmps = 40.0;
        // Reversed on the real robot 2026-12-22: CCW spun away from the shooter and stalled against the indexer.
        public static final InvertedValue kInverted = InvertedValue.Clockwise_Positive;

        /** Dashboard entry: kicker roller rpm while shooting. 0 = kFeedRpm. Above about 2700 runs full speed. */
        public static final String kTuningRpmKey = "Tuning/Kicker RPM";

        // ---- Simulation ----
        // TODO(hardware): roller inertia (reflected to the roller) is a guess.
        public static final double kSimInertiaKgM2 = 0.001;
        public static final double kSimPeriodSeconds = 0.020;
    }

    private enum State {
        STOPPED, FEEDING, DUMPING
    }

    private final TalonFX m_motor = new TalonFX(Constants.kMotorId, CANBuses.kSystems);
    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private final VoltageOut m_fullSpeedRequest = new VoltageOut(Constants.kFullSpeedVolts).withEnableFOC(true);

    private final StatusSignal<AngularVelocity> m_velocity = m_motor.getVelocity();
    private final StatusSignal<Current> m_statorCurrent = m_motor.getStatorCurrent();
    private final StatusSignal<Voltage> m_motorVoltage = m_motor.getMotorVoltage();

    private State m_state = State.STOPPED;
    private double m_targetSurfaceSpeedMps = 0.0;
    private boolean m_clamping = false;
    private boolean m_readyToFeed = false;
    private final Timer m_feedTimer = new Timer();

    // ---- Simulation ----
    private final TalonFXSimState m_motorSim = m_motor.getSimState();
    private DCMotorSim m_rollerSim;

    public Kicker() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        // Brake: stop quickly when feeding ends so a staged ball doesn't roll into the shooter.
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        cfg.MotorOutput.Inverted = Constants.kInverted;
        // Mechanism units = meters of kicker wheel surface (velocity in m/s).
        cfg.Feedback.SensorToMechanismRatio =
            Constants.kGearRatio / (Math.PI * Constants.kWheelDiameterMeters);
        cfg.Slot0.kS = Constants.kS;
        cfg.Slot0.kV = Constants.kV;
        cfg.Slot0.kP = Constants.kP;
        cfg.CurrentLimits.StatorCurrentLimit = Constants.kStatorLimitAmps;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = Constants.kSupplyLimitAmps;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        applyWithRetries(m_motor, cfg);

        BaseStatusSignal.setUpdateFrequencyForAll(50, m_velocity, m_statorCurrent, m_motorVoltage);
        m_motor.optimizeBusUtilization();

        if (RobotBase.isSimulation()) {
            m_motorSim.Orientation = ChassisReference.Clockwise_Positive; // match kInverted
            m_rollerSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(
                    DCMotor.getKrakenX60Foc(1), Constants.kSimInertiaKgM2, Constants.kGearRatio),
                DCMotor.getKrakenX60Foc(1));
        }

        SmartDashboard.putNumber(Constants.kTuningRpmKey, 0.0);
        setDefaultCommand(stop());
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

    /** Runs the kicker at the fixed feed speed (or the dashboard tuning speed), clamped to what the motor can achieve. */
    public Command feed() {
        return runEnd(() -> {
            double requested = tunedSpeedMps(Constants.kFeedRpm / 60.0 * Math.PI * Constants.kWheelDiameterMeters);
            boolean outOfReach = requested > Constants.kMaxCommandSurfaceSpeedMps;
            if (outOfReach && !m_clamping) {
                DriverStation.reportWarning(
                    "Kicker: requested " + requested + " m/s is above the reachable "
                        + Constants.kMaxCommandSurfaceSpeedMps + " m/s; running at full speed", false);
            }
            m_clamping = outOfReach;
            if (outOfReach) {
                // User's rule: if the 80% target can't be reached, just run at full speed.
                m_state = State.FEEDING;
                m_targetSurfaceSpeedMps = Constants.kMaxSurfaceSpeedMps;
                m_motor.setControl(m_fullSpeedRequest);
            } else {
                drive(requested, State.FEEDING);
            }
        }, () -> {
            // Stop when feeding ends. Inside an auto the stop default command can't run (the auto holds this
            // subsystem), so without this the kicker would keep spinning while the robot collects FUEL.
            m_clamping = false;
            m_readyToFeed = false;
            drive(0.0, State.STOPPED);
        }).beforeStarting(() -> {
            m_readyToFeed = false;
            m_feedTimer.restart();
        }).withName("Kicker.feed");
    }

    /** True once the running feed() has reached its speed (or timed out); stays true until it ends. */
    public boolean isReadyToFeed() {
        return m_readyToFeed;
    }

    /** The given speed, unless a tuning roller rpm is typed on the dashboard (never on FMS). */
    private double tunedSpeedMps(double speedMps) {
        double rpm = SmartDashboard.getNumber(Constants.kTuningRpmKey, 0.0);
        if (rpm > 0.0 && !DriverStation.isFMSAttached()) {
            return rpm / 60.0 * Math.PI * Constants.kWheelDiameterMeters;
        }
        return speedMps;
    }

    /** Runs backwards to push FUEL out of the kicker while the intake dumps. */
    public Command dump() {
        return runEnd(() -> drive(-Constants.kDumpSurfaceSpeedMps, State.DUMPING), () -> drive(0.0, State.STOPPED))
            .withName("Kicker.dump");
    }

    /** Stop (coast). Default command. */
    public Command stop() {
        return run(() -> drive(0.0, State.STOPPED)).withName("Kicker.stop");
    }

    private void drive(double surfaceSpeedMps, State state) {
        m_state = state;
        m_targetSurfaceSpeedMps = surfaceSpeedMps;
        m_motor.setControl(m_velocityRequest.withVelocity(surfaceSpeedMps));
    }

    // ------------------------------------------------------------------ periodic

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(m_velocity, m_statorCurrent, m_motorVoltage);
        if (m_state == State.FEEDING && !m_readyToFeed) {
            m_readyToFeed = m_velocity.getValueAsDouble() >= Constants.kReadyFraction * m_targetSurfaceSpeedMps
                || m_feedTimer.hasElapsed(Constants.kReadyTimeoutSeconds);
        }
        SmartDashboard.putNumber("Kicker/Applied Volts", m_motorVoltage.getValueAsDouble());
        SmartDashboard.putNumber("Kicker/Roller RPM",
            m_velocity.getValueAsDouble() / (Math.PI * Constants.kWheelDiameterMeters) * 60.0);
        SmartDashboard.putNumber("Kicker/Target Surface Speed (mps)", m_targetSurfaceSpeedMps);
        SmartDashboard.putNumber("Kicker/Surface Speed (mps)", m_velocity.getValueAsDouble());
        SmartDashboard.putNumber("Kicker/Stator Current (A)", m_statorCurrent.getValueAsDouble());
        SmartDashboard.putString("Kicker/State", m_state.name());
    }

    @Override
    public void simulationPeriodic() {
        m_motorSim.setSupplyVoltage(RoboRioSim.getVInVoltage());
        m_rollerSim.setInputVoltage(m_motorSim.getMotorVoltage());
        m_rollerSim.update(Constants.kSimPeriodSeconds);
        // Rotor units = mechanism units * gear ratio.
        double rotorRps = m_rollerSim.getAngularVelocityRadPerSec() / (2.0 * Math.PI) * Constants.kGearRatio;
        m_motorSim.setRotorVelocity(rotorRps);
        m_motorSim.addRotorPosition(rotorRps * Constants.kSimPeriodSeconds);
    }
}
