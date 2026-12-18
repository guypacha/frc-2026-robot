package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Checks that the PathPlanner auto files load and that the paths stay clear of the blue HUB. */
class AutoFilesTest {
    private static final String kAuto = "Middle Intake and Shoot";
    // HUB footprint is about 1.2 m square; robot half-diagonal is about 0.6 m.
    private static final double kHubClearanceMeters = 0.6 + 0.6;

    @BeforeAll
    static void setup() {
        assertTrue(HAL.initialize(500, 0));
    }

    @Test
    void autoLoadsAndPathsAvoidHub() throws Exception {
        List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(kAuto);
        assertEquals(2, paths.size());
        RobotConfig config = RobotConfig.fromGUISettings();
        double totalTime = 0;
        for (PathPlannerPath path : paths) {
            PathPlannerTrajectory traj = path.generateTrajectory(
                new ChassisSpeeds(), path.getIdealStartingState().rotation(), config);
            totalTime += traj.getTotalTimeSeconds();
            for (var state : traj.getStates()) {
                Translation2d p = state.pose.getTranslation();
                assertTrue(p.getDistance(FieldConstants.kBlueHubCenter) > kHubClearanceMeters,
                    path.name + " passes through the HUB at " + p);
            }
        }
        // Two paths plus up to 5 s of AimAndShoot must fit in the 20 s autonomous period.
        assertTrue(totalTime + 5.0 < 20.0, "auto too long: paths take " + totalTime + " s");
        System.out.println("Auto path time: " + totalTime + " s");

        // Shooting spot: inside the shooter table range and back of the robot roughly toward the HUB.
        PathPlannerPath last = paths.get(1);
        Translation2d end = last.getPoint(last.numPoints() - 1).position;
        double dist = end.getDistance(FieldConstants.kBlueHubCenter);
        assertTrue(dist > 1.5 && dist < 5.5, "shooting distance " + dist);
        Rotation2d toHub = FieldConstants.kBlueHubCenter.minus(end).getAngle();
        Rotation2d backHeading = last.getGoalEndState().rotation().plus(Rotation2d.k180deg);
        assertTrue(Math.abs(toHub.minus(backHeading).getDegrees()) < 10.0);
    }
}
