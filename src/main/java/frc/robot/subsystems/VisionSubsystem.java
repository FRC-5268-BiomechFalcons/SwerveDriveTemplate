// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Radians;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import gg.questnav.questnav.QuestNav;
import gg.questnav.questnav.PoseFrame;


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

    private final QuestNav questNav = new QuestNav();
    private static final List<String> limelights = new ArrayList<>(/*
                                                                    * "limelight-shooter",
                                                                    * "limelight" - for example
                                                                    */);

    // Stores all the data needed for a pose estimator vision update
    public record VisionMeasurement(Pose2d pose, double timestampSeconds, Vector<N3> standardDeviations) {
    }

    /** Creates a new VisionSubsystem. */
    private VisionSubsystem() {
    }

    /**
     * Returns the singleton instance of the VisionSubsystem.
     *
     * @return The VisionSubsystem instance.
     */
    public static VisionSubsystem getInstance() {
        return instance;
    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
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
        addQuestNavMeasurement(measurements);

        return measurements;
    }

    /**
     * Adds the newest unread QuestNav pose frame as a vision measurement, if available.
     *
     * @param measurements the list to append a valid measurement to
     */
    private void addQuestNavMeasurement(List<VisionMeasurement> measurements) {
        PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();

        if (poseFrames.length > 0) {
            SmartDashboard.putString("quest state", "quest available");

            PoseFrame poseFrame = poseFrames[poseFrames.length - 1];
            Pose3d questPose = poseFrame.questPose3d();
            Pose3d robotPose = questPose.transformBy(Constants.QuestConstants.ROBOT_TO_QUEST.inverse());

            SmartDashboard.putNumber("quest x", robotPose.getX());
            SmartDashboard.putNumber("quest y", robotPose.getY());
            SmartDashboard.putNumber("quest theta", robotPose.getRotation().getMeasureZ().in(Degrees));

            measurements.add(
                    new VisionMeasurement(robotPose.toPose2d(), poseFrame.dataTimestamp(), kQuestNavStdDevs));
        } else {
            SmartDashboard.putString("quest state", "no quest");
        }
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
     * Adds the Limelight's pose estimate when it passes the vision quality filters.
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

        measurements.add(
                new VisionMeasurement(estimatedPose.pose, estimatedPose.timestampSeconds, kLimelightStdDevs));
    }
}
