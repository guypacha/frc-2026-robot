package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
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
 * Kicker: a roller that feeds FUEL from the indexer into the shooter at full speed.
 * See docs/robot-spec.md, "Mechanism: Kicker".
 */
public class Kicker extends SubsystemBase {

    public static final class Constants {
        private Constants() {}

        // TODO(hardware): CAN ID 31 is a placeholder.
        public static final int kMotorId = 31;
        public static final double kGearRatio = 1.5; // motor : kicker roller

        public static final double kFeedVolts = 12.0;

        // TODO(hardware): current limits are placeholders.
        public static final double kStatorLimitAmps = 60.0;
        public static final double kSupplyLimitAmps = 40.0;
        // TODO(hardware): verify positive output moves FUEL into the shooter; flip if not.
        public static final InvertedValue kInverted = InvertedValue.CounterClockwise_Positive;

        // ---- Simulation ----
        // TODO(hardware): roller inertia (reflected to the roller) is a guess.
        public static final double kSimInertiaKgM2 = 0.001;
        public static final double kSimPeriodSeconds = 0.020;
    }

    private enum State {
        STOPPED, FEEDING
    }

    private final TalonFX m_motor = new TalonFX(Constants.kMotorId);
    private final VoltageOut m_voltageRequest = new VoltageOut(0).withEnableFOC(true);

    private final StatusSignal<AngularVelocity> m_velocity = m_motor.getVelocity();
    private final StatusSignal<Current> m_statorCurrent = m_motor.getStatorCurrent();
    private final StatusSignal<Voltage> m_motorVoltage = m_motor.getMotorVoltage();

    private State m_state = State.STOPPED;

    // ---- Simulation ----
    private final TalonFXSimState m_motorSim = m_motor.getSimState();
    private DCMotorSim m_rollerSim;

    public Kicker() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        cfg.MotorOutput.Inverted = Constants.kInverted;
        // Velocity/position are in roller units.
        cfg.Feedback.SensorToMechanismRatio = Constants.kGearRatio;
        cfg.CurrentLimits.StatorCurrentLimit = Constants.kStatorLimitAmps;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = Constants.kSupplyLimitAmps;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        applyWithRetries(m_motor, cfg);

        BaseStatusSignal.setUpdateFrequencyForAll(50, m_velocity, m_statorCurrent, m_motorVoltage);
        m_motor.optimizeBusUtilization();

        if (RobotBase.isSimulation()) {
            m_rollerSim = new DCMotorSim(
                LinearSystemId.createDCMotorSystem(
                    DCMotor.getKrakenX60Foc(1), Constants.kSimInertiaKgM2, Constants.kGearRatio),
                DCMotor.getKrakenX60Foc(1));
        }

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

    /** Full-speed roller into the shooter. Only run this while the shooter is ready. */
    public Command feed() {
        return run(() -> drive(Constants.kFeedVolts, State.FEEDING)).withName("Kicker.feed");
    }

    /** Stop (coast). Default command. */
    public Command stop() {
        return run(() -> drive(0.0, State.STOPPED)).withName("Kicker.stop");
    }

    private void drive(double volts, State state) {
        m_state = state;
        m_motor.setControl(m_voltageRequest.withOutput(volts));
    }

    // ------------------------------------------------------------------ periodic

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(m_velocity, m_statorCurrent, m_motorVoltage);
        SmartDashboard.putNumber("Kicker/Applied Volts", m_motorVoltage.getValueAsDouble());
        SmartDashboard.putNumber("Kicker/Roller Velocity (rps)", m_velocity.getValueAsDouble());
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
