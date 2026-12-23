// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;


public class VisionSubsystem extends SubsystemBase {
    private static final VisionSubsystem instance = new VisionSubsystem();

    // Standard deviations for vision measurements: x (meters), y (meters), theta (radians)
    // Limelight's MegaTag1 example (current): large theta deviation leaves heading to the gyro.
    // https://docs.limelightvision.io/docs/docs-limelight/tutorials/tutorial-swerve-pose-estimation
    private static final Vector<N3> kLimelightStdDevs = VecBuilder.fill(0.50, 0.50, 9999999);
    // For MegaTag2, also switch to getBotPoseEstimate_wpiBlue_MegaTag2 and publish robot orientation.
    // private static final Vector<N3> kLimelightStdDevs = VecBuilder.fill(0.70, 0.70, 9999999);
    // QuestNav guide example: 20 mm X/Y and 5 degrees of heading uncertainty.
    // https://questnav.gg/docs/getting-started/robot-code/
    private static final Vector<N3> kQuestNavStdDevs = VecBuilder.fill(0.02, 0.02, Degrees.of(5).in(Radians));
    private static final AprilTagFieldLayout kFieldLayout = AprilTagFieldLayout
            .loadField(AprilTagFields.kDefaultField);
    private static final int kLowBatteryPercent = 20;

    private final QuestNav questNav = new QuestNav();
    private static final List<String> limelights = new ArrayList<>(/*
                                                                    * "limelight-shooter",
                                                                    * "limelight" - for example
                                                                    */);
    private double lastQuestPoseTimestamp = -1;

    // Stores all the data needed for a pose estimator vision update
    public record VisionMeasurement(Pose2d pose, double timestampSeconds, Vector<N3> standardDeviations) {
    }

    /** Creates the singleton vision subsystem and registers QuestNav event handlers. */
    private VisionSubsystem() {
        questNav.onConnected(() -> SmartDashboard.putString("QuestNav/Event", "Connected"));
        questNav.onDisconnected(() -> {
            SmartDashboard.putString("QuestNav/Event", "Disconnected");
            DriverStation.reportWarning("QuestNav disconnected", false);
        });
        questNav.onTrackingAcquired(() -> SmartDashboard.putString("QuestNav/Event", "Tracking acquired"));
        questNav.onTrackingLost(() -> {
            SmartDashboard.putString("QuestNav/Event", "Tracking lost");
            DriverStation.reportWarning("QuestNav tracking lost", false);
        });
        questNav.onLowBattery(kLowBatteryPercent, level -> {
            SmartDashboard.putString("QuestNav/Event", "Low battery: " + level + "%");
            DriverStation.reportWarning("QuestNav battery low: " + level + "%", false);
        });
        questNav.onCommandSuccess(response -> SmartDashboard.putString("QuestNav/CommandResponse",
                "Succeeded: " + response.getCommandId()));
        questNav.onCommandFailure(response -> {
            SmartDashboard.putString("QuestNav/CommandResponse", "Failed: " + response.getErrorMessage());
            DriverStation.reportError("QuestNav pose reset failed: " + response.getErrorMessage(), false);
        });
    }

    /**
     * Returns the singleton instance of the VisionSubsystem.
     *
     * @return The VisionSubsystem instance.
     */
    public static VisionSubsystem getInstance() {
        return instance;
    }

    /**
     * Runs the subsystem scheduler hook. Vision measurements are polled synchronously by the drivetrain.
     */
    @Override
    public void periodic() {
        // This method will be called once per scheduler run
    }

    /**
     * Sets QuestNav's pose to match the specified robot pose.
     *
     * @param pose the robot pose
     */
    public void setRobotPose(Pose2d pose) {
        Pose3d pose3d = new Pose3d(pose);
        questNav.setPose(pose3d.transformBy(Constants.QuestConstants.ROBOT_TO_QUEST));
    }

    /**
     * Polls the configured vision sources for new measurements.
     *
     * @return the valid measurements available during this poll
     */
    public List<VisionMeasurement> getVisionMeasurements() {
        List<VisionMeasurement> measurements = new ArrayList<>();

        // Process Limelight measurements
        limelights.forEach(limelight -> addLimelightMeasurement(limelight, measurements));

        // Process QuestNav measurements
        questNav.commandPeriodic();
        addQuestNavMeasurements(measurements);

        return measurements;
    }

    /**
     * Adds the Limelight pose estimate if it passes the vision quality and field-bound filters.
     *
     * @param limelight the Limelight table name
     * @param measurements the list to append a valid measurement to
     */
    private void addLimelightMeasurement(String limelight, List<VisionMeasurement> measurements) {
        LimelightHelpers.PoseEstimate estimatedPose = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelight);

        if (estimatedPose.tagCount <= 0) {
            return;
        }
        if (estimatedPose.tagCount == 1 && estimatedPose.rawFiducials.length == 1) {
            if (estimatedPose.rawFiducials[0].ambiguity > .7) {
                return;
            }
            if (estimatedPose.rawFiducials[0].distToCamera > 3) {
                return;
            }
        }
        if (isPoseOutOfBounds(new Pose3d(estimatedPose.pose))) {
            return;
        }

        measurements.add(
                new VisionMeasurement(estimatedPose.pose, estimatedPose.timestampSeconds, kLimelightStdDevs));
    }

    /**
     * Adds valid QuestNav frames as vision measurements and updates QuestNav status.
     *
     * @param measurements the list to append valid measurements to
     */
    private void addQuestNavMeasurements(List<VisionMeasurement> measurements) {
        boolean connected = questNav.isConnected();
        logQuestNavStatus(connected);

        // If QuestNav is not connected, log diagnostics and return early
        if (!connected) {
            logQuestNavFrameDiagnostics(0, 0, 0, null);
            return;
        }

        // Read unread frames and add tracking poses within the field boundaries to the measurements list.
        PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();
        int acceptedFrames = 0;
        int rejectedFrames = 0;
        Pose3d latestAcceptedPose = null;
        for (PoseFrame poseFrame : poseFrames) {
            Pose3d questPose = poseFrame.questPose3d();
            Pose3d robotPose = questPose.transformBy(Constants.QuestConstants.ROBOT_TO_QUEST.inverse());

            if (!poseFrame.isTracking() || isPoseOutOfBounds(robotPose)) {
                rejectedFrames++;
                continue;
            }

            measurements.add(
                    new VisionMeasurement(robotPose.toPose2d(), poseFrame.dataTimestamp(), kQuestNavStdDevs));
            lastQuestPoseTimestamp = poseFrame.dataTimestamp();
            latestAcceptedPose = robotPose;
            acceptedFrames++;
        }

        // Log diagnostics for the current batch of unread QuestNav frames
        logQuestNavFrameDiagnostics(poseFrames.length, acceptedFrames, rejectedFrames, latestAcceptedPose);
    }

    /**
    * Checks whether a pose is outside the field boundaries.
    *
    * @param pose the robot pose to check
    * @return {@code true} if the pose is outside the field boundaries
    */
    private boolean isPoseOutOfBounds(Pose3d pose) {
        return pose.getX() < 0.0 || pose.getX() > kFieldLayout.getFieldLength() || pose.getY() < 0.0 ||
            pose.getY() > kFieldLayout.getFieldWidth();
    }

    /**
     * Publishes QuestNav connection, tracking, latency, battery, and tracking-loss diagnostics.
     *
     * @param connected whether QuestNav is connected
     */
    private void logQuestNavStatus(boolean connected) {
        boolean tracking = questNav.isTracking();
        SmartDashboard.putBoolean("QuestNav/Connected", connected);
        SmartDashboard.putBoolean("QuestNav/Tracking", tracking);
        SmartDashboard.putNumber("QuestNav/Latency", questNav.getLatency());
        SmartDashboard.putString("QuestNav/Status",
                !connected ? "Disconnected" : tracking ? "Tracking" : "Connected, not tracking");

        var batteryPercent = questNav.getBatteryPercent();
        batteryPercent.ifPresent(percent -> SmartDashboard.putNumber("QuestNav/BatteryPercent", percent));

        var trackingLostCount = questNav.getTrackingLostCounter();
        trackingLostCount.ifPresent(count -> SmartDashboard.putNumber("QuestNav/TrackingLostCount", count));
    }

    /**
     * Publishes diagnostics for the current batch of unread QuestNav frames.
     *
     * @param unreadFrames the number of frames read
     * @param acceptedFrames the number of frames accepted for pose fusion
     * @param rejectedFrames the number of frames rejected
     * @param latestAcceptedPose the newest accepted robot pose, or {@code null} if none were accepted
     */
    private void logQuestNavFrameDiagnostics(int unreadFrames, int acceptedFrames, int rejectedFrames,
            Pose3d latestAcceptedPose) {
        SmartDashboard.putNumber("QuestNav/UnreadFrames", unreadFrames);
        SmartDashboard.putNumber("QuestNav/AcceptedFrames", acceptedFrames);
        SmartDashboard.putNumber("QuestNav/RejectedFrames", rejectedFrames);
        if (latestAcceptedPose != null) {
            SmartDashboard.putNumber("QuestNav/RobotPoseX", latestAcceptedPose.getX());
            SmartDashboard.putNumber("QuestNav/RobotPoseY", latestAcceptedPose.getY());
            SmartDashboard.putNumber("QuestNav/RobotPoseHeadingDegrees",
                    latestAcceptedPose.getRotation().getMeasureZ().in(Degrees));
        }
        updateTimeSinceLastQuestPose();
    }

    /**
     * Publishes the elapsed time since the last accepted QuestNav pose.
     */
    private void updateTimeSinceLastQuestPose() {
        if (lastQuestPoseTimestamp > 0) {
            SmartDashboard.putNumber("QuestNav/TimeSinceLastPose",
                    Timer.getTimestamp() - lastQuestPoseTimestamp);
        }
    }
}
