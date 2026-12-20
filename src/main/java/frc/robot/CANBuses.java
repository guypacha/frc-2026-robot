package frc.robot;

import com.ctre.phoenix6.CANBus;

/**
 * CAN buses on the robot (team, 2026-12-20).
 * Swerve (drive, steer, CANcoders, Pigeon) is on the "swerve" CANivore: see {@code TunerConstants.kCANBus}.
 * The mechanisms (intake, indexer, kicker, shooter) are on a second CANivore named "subsystems".
 * The name must match the CANivore name set in Phoenix Tuner X exactly.
 */
public final class CANBuses {
    private CANBuses() {}

    // TODO(hardware): team listed intake, indexer and shooter on the CANivore; kicker assumed on it too. Confirm in Tuner X.
    public static final CANBus kSystems = new CANBus("subsystems");
}
