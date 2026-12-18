package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Shoot-on-the-move math. A FUEL leaves the robot carrying the robot's own field velocity, so while moving we aim
 * at a "virtual target": the HUB shifted by minus (robot velocity x time of flight). Aiming the shooter side at
 * that point and spinning up for its distance puts the shot in the real HUB. Time of flight depends on distance,
 * so the solution is iterated a few times.
 *
 * <p>All positions and velocities are in the blue-origin field frame (meters, m/s), so it works for both alliances.
 */
public final class ShotCalculator {
    private ShotCalculator() {}

    /** Result of one solve. */
    public record Solution(Translation2d virtualTarget, double effectiveDistanceMeters, Rotation2d aimHeading) {}

    /**
     * TODO(tune): FUEL time of flight (s) vs distance to the HUB (m). Placeholder estimates for a fixed-angle
     * shooter; measure with high-speed video once the shooter is built (same rows as the rpm table).
     */
    private static final double[][] kDistanceToTimeOfFlight = {
        {1.5, 0.70},
        {2.5, 0.82},
        {3.5, 0.95},
        {4.5, 1.08},
        {5.5, 1.20},
    };
    // TODO(tune): delay from deciding to shoot until the FUEL actually leaves (feed path + loop latency), seconds.
    public static final double kReleaseLatencySeconds = 0.10;
    private static final int kIterations = 4;

    private static final InterpolatingDoubleTreeMap kTofTable = new InterpolatingDoubleTreeMap();
    static {
        for (double[] row : kDistanceToTimeOfFlight) {
            kTofTable.put(row[0], row[1]);
        }
    }

    public static double timeOfFlightSeconds(double distanceMeters) {
        return kTofTable.get(distanceMeters);
    }

    /**
     * @param robotPosition current robot position (field frame)
     * @param fieldSpeeds robot velocity in the field frame (use {@link ChassisSpeeds#fromRobotRelativeSpeeds})
     * @param hub real HUB center (field frame)
     * @param shooterSide which robot side the FUEL leaves from, as a rotation from robot front (back = 180 deg)
     */
    public static Solution solve(Translation2d robotPosition, ChassisSpeeds fieldSpeeds, Translation2d hub,
                                 Rotation2d shooterSide) {
        Translation2d velocity = new Translation2d(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond);
        // Where the robot will be when the FUEL is released.
        Translation2d release = robotPosition.plus(velocity.times(kReleaseLatencySeconds));
        Translation2d target = hub;
        for (int i = 0; i < kIterations; i++) {
            double tof = timeOfFlightSeconds(target.getDistance(release));
            target = hub.minus(velocity.times(tof));
        }
        Translation2d toTarget = target.minus(release);
        Rotation2d heading = toTarget.getAngle().minus(shooterSide);
        return new Solution(target, toTarget.getNorm(), heading);
    }
}
