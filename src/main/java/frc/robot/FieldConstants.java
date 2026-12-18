package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

/** Field geometry derived from the 2026 AprilTag layout (blue-origin coordinates, meters). */
public final class FieldConstants {
    private FieldConstants() {}

    public static final AprilTagFieldLayout kLayout =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    private static final int[] kBlueHubTagIds = {18, 19, 20, 21, 24, 25, 26, 27};
    private static final int[] kRedHubTagIds = {2, 3, 4, 5, 8, 9, 10, 11};

    /** Blue HUB center from the blue HUB AprilTags (18-21, 24-27). */
    public static final Translation2d kBlueHubCenter = averageTagPosition(kBlueHubTagIds);
    /** Red HUB center from the red HUB AprilTags (2-5, 8-11). */
    public static final Translation2d kRedHubCenter = averageTagPosition(kRedHubTagIds);

    /** HUB center for the current Driver Station alliance (blue if unknown). */
    public static Translation2d getAllianceHubCenter() {
        return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
            ? kRedHubCenter
            : kBlueHubCenter;
    }

    /** Distance in meters from a field position to the alliance HUB center. */
    /** ALLIANCE ZONE depth from the alliance wall (2026 game manual: 158.6 in). */
    public static final double kAllianceZoneDepthMeters = edu.wpi.first.math.util.Units.inchesToMeters(158.6);

    /** True when the given field position (blue origin) is inside our ALLIANCE ZONE (DS alliance, default blue). */
    public static boolean isInAllianceZone(Translation2d position) {
        boolean red = edu.wpi.first.wpilibj.DriverStation.getAlliance()
            .orElse(edu.wpi.first.wpilibj.DriverStation.Alliance.Blue) == edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
        return red
            ? position.getX() >= kLayout.getFieldLength() - kAllianceZoneDepthMeters
            : position.getX() <= kAllianceZoneDepthMeters;
    }

    public static double distanceToAllianceHubMeters(Translation2d position) {
        return position.getDistance(getAllianceHubCenter());
    }

    /**
     * Center of the tag ring: midpoint of the tags' bounding box. A plain mean of the 8 tags is biased
     * (~9 cm in x) because the tags are unevenly distributed around the HUB faces; the bounding-box
     * midpoint gives the geometric center (blue ~4.63, 4.03 m; red ~11.92, 4.03 m).
     */
    private static Translation2d averageTagPosition(int[] ids) {
        double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
        for (int id : ids) {
            var pose = kLayout.getTagPose(id)
                .orElseThrow(() -> new IllegalStateException("Missing AprilTag " + id));
            minX = Math.min(minX, pose.getX());
            maxX = Math.max(maxX, pose.getX());
            minY = Math.min(minY, pose.getY());
            maxY = Math.max(maxY, pose.getY());
        }
        return new Translation2d((minX + maxX) / 2.0, (minY + maxY) / 2.0);
    }
}
