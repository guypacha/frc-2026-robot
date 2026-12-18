package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import org.junit.jupiter.api.Test;

class ShotCalculatorTest {
    private static final Translation2d kHub = new Translation2d(4.625, 4.035);

    @Test
    void standingStillAimsStraightAtHub() {
        var robot = new Translation2d(2.625, 4.035); // 2 m straight in front of the HUB (on the blue side)
        var s = ShotCalculator.solve(robot, new ChassisSpeeds(), kHub, Rotation2d.k180deg);
        assertEquals(2.0, s.effectiveDistanceMeters(), 1e-6);
        assertEquals(kHub, s.virtualTarget());
        // Back faces +x, so the robot front points at 180 deg.
        assertEquals(180.0, Math.abs(s.aimHeading().getDegrees()), 1e-6);
    }

    @Test
    void drivingSidewaysLeadsTheShot() {
        var robot = new Translation2d(2.625, 4.035);
        var s = ShotCalculator.solve(robot, new ChassisSpeeds(0, 2.0, 0), kHub, Rotation2d.k180deg);
        // Moving +y at 2 m/s: aim point moves to -y by about v * tof.
        assertTrue(s.virtualTarget().getY() < kHub.getY() - 1.0, "target y " + s.virtualTarget().getY());
        // The virtual target satisfies its own time of flight: release + v*tof lands in the HUB.
        var release = robot.plus(new Translation2d(0, 2.0).times(ShotCalculator.kReleaseLatencySeconds));
        double tof = ShotCalculator.timeOfFlightSeconds(s.effectiveDistanceMeters());
        var landing = s.virtualTarget().plus(new Translation2d(0, 2.0).times(tof));
        assertEquals(0.0, landing.getDistance(kHub), 0.02);
        assertTrue(release.getDistance(robot) > 0);
    }

    @Test
    void drivingTowardHubShortensTheShot() {
        var robot = new Translation2d(1.625, 4.035);
        var still = ShotCalculator.solve(robot, new ChassisSpeeds(), kHub, Rotation2d.k180deg);
        var toward = ShotCalculator.solve(robot, new ChassisSpeeds(1.5, 0, 0), kHub, Rotation2d.k180deg);
        var away = ShotCalculator.solve(robot, new ChassisSpeeds(-1.5, 0, 0), kHub, Rotation2d.k180deg);
        assertTrue(toward.effectiveDistanceMeters() < still.effectiveDistanceMeters());
        assertTrue(away.effectiveDistanceMeters() > still.effectiveDistanceMeters());
    }
}
