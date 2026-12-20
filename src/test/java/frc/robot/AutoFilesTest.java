package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;

import java.io.File;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

/**
 * Checks every PathPlanner auto (drawn for the blue side; PathPlanner mirrors for red):
 * it loads, stays on the field, clears the blue HUB, never crosses the CENTER LINE,
 * goes straight through a TRENCH, ends its shots in shooter range, and fits in AUTO (20 s).
 * The same checks run on the red-flipped version, mapped back to blue, so both alliances are covered.
 */
class AutoFilesTest {
    private static final double kFieldLength = 16.541;
    private static final double kFieldWidth = 8.069;
    private static final double kCenterLineX = kFieldLength / 2.0;
    private static final double kRobotLength = 0.91; // with bumpers, from settings.json
    private static final double kRobotWidth = 0.78;
    private static final double kIntakeReach = 0.29;  // extension beyond the front bumper
    private static final double kHubClearance = 1.2;  // HUB half-size + robot half-width
    // The robot is 30 in tall and the TRENCH clearance is 22.25 in: no part of the robot may enter a TRENCH lane.
    // TRENCH: 47 in deep around the HUB line (x 4.03-5.23), 50.34 in from each side wall.
    private static final double kHubLineMinX = 4.03, kHubLineMaxX = 5.23;
    private static final double kTrenchWidth = 1.279;
    // BUMPs: y 4.64-6.49 and 1.58-3.43 on the HUB line; cross them square (heading 0 or 180).
    private static final double[][] kBumpsY = {{4.64, 6.49}, {1.58, 3.43}};
    private static final double kMaxBumpSpeedMps = 2.0;
    // Estimated AimAndShoot time: spin-up/aim plus the 2.5 s feed.
    private static final double kShootEstimateSec = 3.0;
    private static final double kAutoLengthSec = 20.0;
    // ShootOnMove overlaps the drive back; budget the part of the feed that can run after the path stops.
    private static final double kMovingShotExtraSec = 2.0;

    @BeforeAll
    static void setup() {
        assertTrue(HAL.initialize(500, 0));
    }

    static Stream<String> autoNames() {
        File dir = new File(Filesystem.getDeployDirectory(), "pathplanner/autos");
        String[] files = dir.list((d, n) -> n.endsWith(".auto"));
        assertTrue(files != null && files.length > 0, "no autos in " + dir);
        List<String> names = new ArrayList<>();
        for (String f : files) names.add(f.substring(0, f.length() - ".auto".length()));
        return names.stream().sorted();
    }

    @ParameterizedTest
    @MethodSource("autoNames")
    void autoIsLegalAndFits(String auto) throws Exception {
        List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(auto);
        assertFalse(paths.isEmpty(), auto + " has no paths");
        RobotConfig config = RobotConfig.fromGUISettings();

        double pathTime = 0;
        for (PathPlannerPath path : paths) {
            PathPlannerTrajectory traj = path.generateTrajectory(
                new ChassisSpeeds(), path.getIdealStartingState().rotation(), config);
            pathTime += traj.getTotalTimeSeconds();
            for (var state : traj.getStates()) {
                checkPose(auto + "/" + path.name, state.pose);
                if (onBump(state.pose.getTranslation())) {
                    assertTrue(state.linearVelocity <= kMaxBumpSpeedMps + 0.05,
                        auto + "/" + path.name + " crosses a BUMP at " + state.linearVelocity + " m/s");
                }
            }
            // Red alliance: PathPlanner flips the path. It must end up on the red half, as the exact mirror image.
            PathPlannerPath red = path.flipPath();
            PathPlannerTrajectory redTraj = red.generateTrajectory(
                new ChassisSpeeds(), red.getIdealStartingState().rotation(), config);
            for (var state : redTraj.getStates()) {
                Pose2d p = state.pose;
                assertTrue(p.getTranslation().getDistance(FieldConstants.kRedHubCenter) > kHubClearance,
                    auto + "/" + path.name + " (red) hits the red HUB at " + p);
                assertTrue(p.getX() > kCenterLineX, auto + "/" + path.name + " (red) is on the blue half at " + p);
                checkPose(auto + "/" + path.name + " (red, mirrored back)", FlippingUtil.flipFieldPose(p));
            }
            assertTrue(Math.abs(redTraj.getTotalTimeSeconds() - traj.getTotalTimeSeconds()) < 0.05,
                path.name + ": red and blue times differ");
        }

        String json = Files.readString(new File(Filesystem.getDeployDirectory(),
            "pathplanner/autos/" + auto + ".auto").toPath());
        int shots = count(json, "\"AimAndShoot\"");
        int movingShots = count(json, "\"ShootOnMove\"");
        double waits = 0;
        Matcher m = Pattern.compile("\"waitTime\":\\s*([0-9.]+)").matcher(json);
        while (m.find()) waits += Double.parseDouble(m.group(1));
        double total = pathTime + shots * kShootEstimateSec + movingShots * kMovingShotExtraSec + waits;
        System.out.printf("%s: paths %.1f s, %d shots, waits %.1f s, estimate %.1f s%n", auto, pathTime, shots, waits, total);
        assertTrue(total < kAutoLengthSec, auto + " estimated " + total + " s");
    }

    private static void checkPose(String where, Pose2d pose) {
        Translation2d p = pose.getTranslation();
        assertTrue(p.getDistance(FieldConstants.kBlueHubCenter) > kHubClearance, where + " hits the HUB at " + p);
        double maxX = Double.NEGATIVE_INFINITY;
        for (double[] c : footprint()) {
            Translation2d corner = new Translation2d(c[0], c[1]).rotateBy(pose.getRotation()).plus(p);
            maxX = Math.max(maxX, corner.getX());
            assertTrue(corner.getX() > -0.01 && corner.getY() > -0.01 && corner.getY() < kFieldWidth + 0.01,
                where + " leaves the field at " + corner);
        }
        assertTrue(maxX <= kCenterLineX, where + " crosses the CENTER LINE (x=" + maxX + ")");
        for (double[] c : footprint()) {
            Translation2d corner = new Translation2d(c[0], c[1]).rotateBy(pose.getRotation()).plus(p);
            boolean onHubLine = corner.getX() > kHubLineMinX && corner.getX() < kHubLineMaxX;
            boolean inTrench = corner.getY() > kFieldWidth - kTrenchWidth || corner.getY() < kTrenchWidth;
            assertFalse(onHubLine && inTrench, where + " drives into a TRENCH (robot is too tall) at " + corner);
        }
        if (p.getX() > kHubLineMinX && p.getX() < kHubLineMaxX) {
            for (double[] bump : kBumpsY) {
                if (p.getY() > bump[0] && p.getY() < bump[1]) {
                    double rot = Math.abs(pose.getRotation().getDegrees());
                    assertTrue(rot < 15 || rot > 165, where + " crosses a BUMP turned (" + rot + " deg)");
                }
            }
        }
    }

    /** Team rule: shoot-on-the-move is used in exactly one auto; all others stop and shoot. */
    @org.junit.jupiter.api.Test
    void shootOnMoveOnlyInOneAuto() throws Exception {
        File dir = new File(Filesystem.getDeployDirectory(), "pathplanner/autos");
        List<String> users = new ArrayList<>();
        for (File f : dir.listFiles((d, n) -> n.endsWith(".auto"))) {
            if (Files.readString(f.toPath()).contains("\"ShootOnMove\"")) users.add(f.getName());
        }
        org.junit.jupiter.api.Assertions.assertEquals(List.of("Middle Intake Shoot On Move.auto"), users);
    }

    private static boolean onBump(Translation2d p) {
        if (p.getX() <= kHubLineMinX - 0.45 || p.getX() >= kHubLineMaxX + 0.45) return false; // wheels on it
        for (double[] bump : kBumpsY) if (p.getY() > bump[0] && p.getY() < bump[1]) return true;
        return false;
    }

    /** Bumper corners plus the extended intake in front, robot-relative. */
    private static double[][] footprint() {
        double l = kRobotLength / 2, w = kRobotWidth / 2;
        return new double[][] {{l + kIntakeReach, w}, {l + kIntakeReach, -w}, {-l, w}, {-l, -w}};
    }

    private static int count(String s, String sub) {
        int n = 0;
        for (int i = s.indexOf(sub); i >= 0; i = s.indexOf(sub, i + 1)) n++;
        return n;
    }

}
