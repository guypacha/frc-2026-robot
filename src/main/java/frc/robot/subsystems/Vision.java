package frc.robot.subsystems;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;

/**
 * Limelight 3G MegaTag2 localization. Fuses accepted estimates into the CTRE swerve pose estimator.
 * Sensors read: drivetrain pose yaw (Pigeon 2 via odometry), yaw rate, Limelight MegaTag2 estimate, and MegaTag1 while disabled (to seed the heading).
 */
public class Vision extends SubsystemBase {
    public static final class Constants {
        // Team wrote "limelight gg"; Limelight hostnames can't contain spaces, so it must be set as "limelight-gg"
        // in the Limelight web UI. TODO(hardware): confirm the exact name shown in the Limelight UI.
        public static final String kLimelightName = "limelight-gg";

        // Measured on the robot (team, 2026-12-21). The code sends this to the Limelight itself.
        // TODO(hardware): yaw 0 = camera faces the intake; use 180 if it faces the shooter (not confirmed yet).
        // Forward/side(right)/up in meters, angles in degrees.
        public static final double kCameraForwardMeters = -0.09;
        public static final double kCameraSideRightMeters = 0.00;
        public static final double kCameraUpMeters = 0.70;
        public static final double kCameraRollDeg = 0.0;
        public static final double kCameraPitchDeg = 0.0;
        public static final double kCameraYawDeg = 0.0;

        public static final double kMaxYawRateDegPerSec = 360.0;
        public static final double kMaxAvgTagDistMeters = 5.0;

        // While disabled, MegaTag1 (which doesn't need the gyro) resets the whole pose, including heading, so
        // MegaTag2 and auto-aim have the right field heading even if teleop starts without an auto (e.g. red side).
        // Only trusted with 2+ tags, or 1 close tag with low pose ambiguity.
        public static final double kSeedMaxAvgTagDistMeters = 4.0;
        public static final double kSeedMaxSingleTagDistMeters = 3.0;
        public static final double kSeedMaxSingleTagAmbiguity = 0.1;

        public static final double kStdDevXMeters = 0.7;
        public static final double kStdDevYMeters = 0.7;
        public static final double kStdDevThetaRad = 9999999.0;

        public static final AprilTagFieldLayout kFieldLayout =
            AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
        public static final double kFieldLengthMeters = kFieldLayout.getFieldLength();
        public static final double kFieldWidthMeters = kFieldLayout.getFieldWidth();
    }

    private final CommandSwerveDrivetrain m_drivetrain;
    private final StructPublisher<Pose2d> m_posePublisher = NetworkTableInstance.getDefault()
        .getStructTopic("Vision/Pose", Pose2d.struct).publish();

    public Vision(CommandSwerveDrivetrain drivetrain) {
        m_drivetrain = drivetrain;
        LimelightHelpers.setCameraPose_RobotSpace(
            Constants.kLimelightName,
            Constants.kCameraForwardMeters,
            Constants.kCameraSideRightMeters,
            Constants.kCameraUpMeters,
            Constants.kCameraRollDeg,
            Constants.kCameraPitchDeg,
            Constants.kCameraYawDeg);
    }

    private boolean m_headingSeeded = false;

    @Override
    public void periodic() {
        if (DriverStation.isDisabled()) {
            seedPoseFromMegaTag1();
        }
        SmartDashboard.putBoolean("Vision/HeadingSeeded", m_headingSeeded);

        var state = m_drivetrain.getState();
        if (state == null || state.Pose == null || state.Speeds == null) {
            publish(false, 0, 0, false, "no drivetrain state", null);
            return;
        }
        double yawDeg = state.Pose.getRotation().getDegrees();
        double yawRateDegPerSec = Units.radiansToDegrees(state.Speeds.omegaRadiansPerSecond);

        LimelightHelpers.SetRobotOrientation(Constants.kLimelightName, yawDeg, yawRateDegPerSec, 0, 0, 0, 0);
        PoseEstimate est = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.kLimelightName);

        String reason;
        if (est == null) {
            reason = "no estimate";
        } else if (est.tagCount == 0) {
            reason = "no tags";
        } else if (Math.abs(yawRateDegPerSec) > Constants.kMaxYawRateDegPerSec) {
            reason = "spinning too fast";
        } else if (est.avgTagDist > Constants.kMaxAvgTagDistMeters) {
            reason = "tags too far";
        } else if (est.pose.getX() < 0 || est.pose.getX() > Constants.kFieldLengthMeters
                || est.pose.getY() < 0 || est.pose.getY() > Constants.kFieldWidthMeters) {
            reason = "pose outside field";
        } else {
            reason = "";
        }

        boolean accepted = reason.isEmpty();
        if (accepted) {
            // CommandSwerveDrivetrain.addVisionMeasurement already converts FPGA time to the Phoenix timebase.
            m_drivetrain.addVisionMeasurement(
                est.pose,
                est.timestampSeconds,
                VecBuilder.fill(Constants.kStdDevXMeters, Constants.kStdDevYMeters, Constants.kStdDevThetaRad));
        }

        boolean hasTarget = est != null && est.tagCount > 0;
        publish(hasTarget, hasTarget ? est.tagCount : 0, hasTarget ? est.avgTagDist : 0,
            accepted, accepted ? "accepted" : reason, est != null ? est.pose : null);
    }

    /**
     * MegaTag2 needs the robot's field heading, but the gyro starts at 0 (facing the red wall) wherever the robot
     * really faces. While disabled the robot is still, so a good MegaTag1 pose can safely replace the odometry pose.
     */
    private void seedPoseFromMegaTag1() {
        PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(Constants.kLimelightName);
        if (mt1 == null || mt1.tagCount == 0 || mt1.pose == null) {
            return;
        }
        boolean multiTag = mt1.tagCount >= 2 && mt1.avgTagDist <= Constants.kSeedMaxAvgTagDistMeters;
        boolean goodSingleTag = mt1.tagCount == 1
            && mt1.avgTagDist <= Constants.kSeedMaxSingleTagDistMeters
            && mt1.rawFiducials != null && mt1.rawFiducials.length == 1
            && mt1.rawFiducials[0].ambiguity <= Constants.kSeedMaxSingleTagAmbiguity;
        boolean onField = mt1.pose.getX() >= 0 && mt1.pose.getX() <= Constants.kFieldLengthMeters
            && mt1.pose.getY() >= 0 && mt1.pose.getY() <= Constants.kFieldWidthMeters;
        if ((multiTag || goodSingleTag) && onField) {
            m_drivetrain.resetPose(mt1.pose);
            m_headingSeeded = true;
        }
    }

    private void publish(boolean hasTarget, int tagCount, double avgDist, boolean accepted, String reason, Pose2d pose) {
        SmartDashboard.putBoolean("Vision/HasTarget", hasTarget);
        SmartDashboard.putNumber("Vision/TagCount", tagCount);
        SmartDashboard.putNumber("Vision/AvgTagDistMeters", avgDist);
        SmartDashboard.putBoolean("Vision/Accepted", accepted);
        SmartDashboard.putString("Vision/RejectReason", reason);
        if (pose != null && hasTarget) {
            m_posePublisher.set(pose);
        }
    }
}
