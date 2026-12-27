package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

import frc.robot.subsystems.Shooter;

class ShooterTableTest {
    @Test
    void interpolatesAndClamps() {
        var t = Shooter.Constants.kRpmTable;
        assertEquals(2575.0, t.get(2.0), 1e-9); // halfway between 2500 (1.5 m) and 2650 (2.5 m)
        assertEquals(2500.0, t.get(0.5), 1e-9);
        assertEquals(3600.0, t.get(9.0), 1e-9);
    }
}
