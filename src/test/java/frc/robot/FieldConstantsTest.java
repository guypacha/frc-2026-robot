package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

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
}
