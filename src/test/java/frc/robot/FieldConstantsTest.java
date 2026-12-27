package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class FieldConstantsTest {
    private static final double kTolMeters = 0.05;

    @Test
    void blueHubCenter() {
        assertEquals(4.63, FieldConstants.kBlueHubCenter.getX(), kTolMeters);
        assertEquals(4.03, FieldConstants.kBlueHubCenter.getY(), kTolMeters);
    }

    @Test
    void redHubCenter() {
        assertEquals(11.92, FieldConstants.kRedHubCenter.getX(), kTolMeters);
        assertEquals(4.03, FieldConstants.kRedHubCenter.getY(), kTolMeters);
    }

    @org.junit.jupiter.api.AfterEach
    void resetAlliance() {
        edu.wpi.first.wpilibj.simulation.DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
        edu.wpi.first.wpilibj.simulation.DriverStationSim.notifyNewData();
    }

    private static void setAlliance(edu.wpi.first.hal.AllianceStationID id) {
        edu.wpi.first.hal.HAL.initialize(500, 0);
        edu.wpi.first.wpilibj.simulation.DriverStationSim.setAllianceStationId(id);
        edu.wpi.first.wpilibj.simulation.DriverStationSim.notifyNewData();
        edu.wpi.first.wpilibj.DriverStation.refreshData();
    }

    @Test
    void blueAllianceUsesBlueHubAndZone() {
        setAlliance(edu.wpi.first.hal.AllianceStationID.Blue2);
        assertEquals(FieldConstants.kBlueHubCenter, FieldConstants.getAllianceHubCenter());
        assertTrue(FieldConstants.isInAllianceZone(new edu.wpi.first.math.geometry.Translation2d(2.0, 4.0)));
        assertFalse(FieldConstants.isInAllianceZone(new edu.wpi.first.math.geometry.Translation2d(14.5, 4.0)));
        assertFalse(FieldConstants.isInAllianceZone(new edu.wpi.first.math.geometry.Translation2d(8.27, 4.0)));
    }

    @Test
    void redAllianceUsesRedHubAndZone() {
        setAlliance(edu.wpi.first.hal.AllianceStationID.Red3);
        assertEquals(FieldConstants.kRedHubCenter, FieldConstants.getAllianceHubCenter());
        assertTrue(FieldConstants.isInAllianceZone(new edu.wpi.first.math.geometry.Translation2d(14.5, 4.0)));
        assertFalse(FieldConstants.isInAllianceZone(new edu.wpi.first.math.geometry.Translation2d(2.0, 4.0)));
        // Mirror images are the same distance from their own alliance's HUB.
        var blueSpot = new edu.wpi.first.math.geometry.Translation2d(2.8, 2.9);
        var redSpot = new edu.wpi.first.math.geometry.Translation2d(16.541 - 2.8, 8.069 - 2.9);
        double red = FieldConstants.distanceToAllianceHubMeters(redSpot);
        setAlliance(edu.wpi.first.hal.AllianceStationID.Blue1);
        assertEquals(FieldConstants.distanceToAllianceHubMeters(blueSpot), red, 0.02);
    }
}
