package frc.robot.subsystems;

import frc.robot.CANBuses;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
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
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Indexer: a belt floor carrying FUEL from the intake/hopper to the kicker.
 * See docs/robot-spec.md, "Mechanism: Indexer".
 */
public class Indexer extends SubsystemBase {

    public static final class Constants {
        private Constants() {}

        public static final int kMotorId = 25;
        public static final double kGearRatio = 5.0 * 24.0 / 18.0; // motor : belt roller (5:1, then 18t -> 24t pulley)

        public static final double kNominalVolts = 12.0;
        public static final double kFeedVolts = 0.25 * kNominalVolts; // tuned 2026-12-27: spaces FUEL so the shooter recovers (was 0.40)
        // TODO(hardware): 15% is a placeholder for "low speed"; tune on the robot.
        public static final double kIntakeAssistVolts = 0.15 * kNominalVolts;
        /** Reverse while the intake dumps (L1), same 15% as intake-assist. */
        public static final double kDumpVolts = -0.15 * kNominalVolts;

        public static final double kStatorLimitAmps = 40.0; // TODO(hardware): placeholder
        // Set on the robot (2026-12-22): positive = FUEL toward the kicker (intake and feed). Verify when feeding the shooter.
        public static final InvertedValue kInverted = InvertedValue.Clockwise_Positive;

        /** Dashboard entry: feed power while shooting, in percent. 0 = kFeedVolts. */
        public static final String kTuningPercentKey = "Tuning/Indexer Percent";

        // ---- Simulation ----
        // TODO(hardware): belt inertia (reflected to the belt roller) is a guess.
        public static final double kSimInertiaKgM2 = 0.002;
        public static final double kSimPeriodSeconds = 0.020;
    }

    private enum State {
        STOPPED, INTAKE_ASSIST, DUMPING, FEEDING
    }

    private final TalonFX m_motor = new TalonFX(Constants.kMotorId, CANBuses.kSystems);
    private final VoltageOut m_voltageRequest = new VoltageOut(0).withEnableFOC(true);

    private final StatusSignal<AngularVelocity> m_velocity = m_motor.getVelocity();
    private final StatusSignal<Current> m_statorCurrent = m_motor.getStatorCurrent();
    private final StatusSignal<Voltage> m_motorVoltage = m_motor.getMotorVoltage();

    private State m_state = State.STOPPED;

    // ---- Simulation ----
    private final TalonFXSimState m_motorSim = m_motor.getSimState();
    private DCMotorSim m_beltSim;

    public Indexer() {
        m_motorSim.Orientation = ChassisReference.Clockwise_Positive; // match kInverted
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        // Brake: hold balls in place on the belt when stopped.
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        cfg.MotorOutput.Inverted = Constants.kInverted;
        // Velocity/position are in belt-roller units.
        cfg.Feedback.SensorToMechanismRatio = Constants.kGearRatio;
        cfg.CurrentLimits.StatorCurrentLimit = Constants.kStatorLimitAmps;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        applyWithRetries(m_motor, cfg);

        BaseStatusSignal.setUpdateFrequencyForAll(50, m_velocity, m_statorCurrent, m_motorVoltage);
        m_motor.optimizeBusUtilization();

        if (RobotBase.isSimulation()) {
            m_beltSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(
                    DCMotor.getKrakenX60Foc(1), Constants.kSimInertiaKgM2, Constants.kGearRatio),
                DCMotor.getKrakenX60Foc(1));
        }

        SmartDashboard.putNumber(Constants.kTuningPercentKey, 0.0);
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

    /** Low-speed belt while the intake is collecting FUEL. */
    public Command intakeAssist() {
        return runEnd(() -> drive(Constants.kIntakeAssistVolts, State.INTAKE_ASSIST), this::stopMotor)
            .withName("Indexer.intakeAssist");
    }

    /** Run the belt backward at low speed to help push FUEL out while the intake dumps. */
    public Command dump() {
        return runEnd(() -> drive(Constants.kDumpVolts, State.DUMPING), this::stopMotor)
            .withName("Indexer.dump");
    }

    /** Full-speed belt toward the kicker. */
    public Command feed() {
        return runEnd(() -> drive(feedVolts(), State.FEEDING), this::stopMotor).withName("Indexer.feed");
    }

    /** Feed voltage, unless a tuning percent is typed on the dashboard (never on FMS). */
    private double feedVolts() {
        double percent = SmartDashboard.getNumber(Constants.kTuningPercentKey, 0.0);
        if (percent > 0.0 && !DriverStation.isFMSAttached()) {
            return Math.min(percent, 100.0) / 100.0 * Constants.kNominalVolts;
        }
        return Constants.kFeedVolts;
    }

    /** Stops the belt when a run command ends. Default commands can't do it inside an auto, which holds the indexer. */
    private void stopMotor() {
        drive(0.0, State.STOPPED);
    }

    /** Stop (brake). Default command. */
    public Command stop() {
        return run(() -> drive(0.0, State.STOPPED)).withName("Indexer.stop");
    }

    private void drive(double volts, State state) {
        m_state = state;
        m_motor.setControl(m_voltageRequest.withOutput(volts));
    }

    // ------------------------------------------------------------------ periodic

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(m_velocity, m_statorCurrent, m_motorVoltage);
        SmartDashboard.putNumber("Indexer/Applied Volts", m_motorVoltage.getValueAsDouble());
        SmartDashboard.putNumber("Indexer/Belt Velocity (rps)", m_velocity.getValueAsDouble());
        SmartDashboard.putNumber("Indexer/Stator Current (A)", m_statorCurrent.getValueAsDouble());
        SmartDashboard.putString("Indexer/State", m_state.name());
    }

    @Override
    public void simulationPeriodic() {
        m_motorSim.setSupplyVoltage(RoboRioSim.getVInVoltage());
        m_beltSim.setInputVoltage(m_motorSim.getMotorVoltage());
        m_beltSim.update(Constants.kSimPeriodSeconds);
        // Rotor units = mechanism units * gear ratio.
        double rotorRps = m_beltSim.getAngularVelocityRadPerSec() / (2.0 * Math.PI) * Constants.kGearRatio;
        m_motorSim.setRotorVelocity(rotorRps);
        m_motorSim.addRotorPosition(rotorRps * Constants.kSimPeriodSeconds);
    }
}
