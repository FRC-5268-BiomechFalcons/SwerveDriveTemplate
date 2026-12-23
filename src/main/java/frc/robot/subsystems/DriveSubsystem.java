// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.DegreesPerSecond;

import java.util.HashMap;
import java.util.Map;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.components.gyro.ADIS16470Gyro;
import frc.robot.components.gyro.Gyro;
import frc.robot.components.swerve.MAXSwerveModule;
import frc.robot.components.swerve.SwerveModule;


public class DriveSubsystem extends SubsystemBase {
    private static final DriveSubsystem instance = new DriveSubsystem();

    // Auto Builder configuration for PathPlanner
    private static final PIDConstants kTranslationController = new PIDConstants(1.0);
    private static final PIDConstants kThetaController = new PIDConstants(1.0);

    // Create MAXSwerveModules and module positions
    private final SwerveModule frontLeft = new MAXSwerveModule(DriveConstants.kFrontLeftDrivingCanId,
        DriveConstants.kFrontLeftTurningCanId, DriveConstants.kFrontLeftChassisAngularOffset);
    private final SwerveModule frontRight = new MAXSwerveModule(DriveConstants.kFrontRightDrivingCanId,
        DriveConstants.kFrontRightTurningCanId, DriveConstants.kFrontRightChassisAngularOffset);
    private final SwerveModule rearLeft = new MAXSwerveModule(DriveConstants.kRearLeftDrivingCanId,
        DriveConstants.kRearLeftTurningCanId, DriveConstants.kBackLeftChassisAngularOffset);
    private final SwerveModule rearRight = new MAXSwerveModule(DriveConstants.kRearRightDrivingCanId,
        DriveConstants.kRearRightTurningCanId, DriveConstants.kBackRightChassisAngularOffset);
    private SwerveModulePosition[] currentModulePositions = getModulePositions();
    private SwerveModulePosition[] prevModulePositions = getModulePositions();

    // The gyro for providing heading data
    private final Gyro gyro = new ADIS16470Gyro();
    private boolean prevGyroConnected = false;
    private Rotation2d currentHeading = new Rotation2d();

    // Vision owns the sensors; the drivetrain owns pose estimation and fusion.
    private final VisionSubsystem visionSubsystem = VisionSubsystem.getInstance();

    // Pose estimator to fuse sensor input and vision measurements for robot localization
    private final SwerveDrivePoseEstimator poseEstimator = new SwerveDrivePoseEstimator(
        DriveConstants.kDriveKinematics, gyro.getHeading(), getModulePositions(), new Pose2d());
    private Pose2d estimatedPoseWithoutGyro = new Pose2d();

    // Visualization and logging
    private final Field2d field = new Field2d();
    private final Map<String, FieldObject2d> visionFieldObjects = new HashMap<>();

    // Percent of max speed, used for fine control
    private double speedModifier = 1.0;
    private boolean pathPlannerConfigured;

    /**
     * Creates a new DriveSubsystem.
     */
    private DriveSubsystem() {
        // Usage reporting for MAXSwerve template
        HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);
        configurePathPlanner();
    }

    /**
     * Returns the singleton instance of the DriveSubsystem.
     *
     * @return The DriveSubsystem instance.
     */
    public static DriveSubsystem getInstance() {
        return instance;
    }

    @Override
    public void periodic() {
        // Sample gyro and module positions once so we use the same values throughout this periodic call
        gyro.update();
        currentModulePositions = getModulePositions();

        // If the gyro is connected, use it for heading; otherwise, integrate wheel motion to estimate heading.
        if (gyro.isConnected()) {
            // On gyro reconnect: align gyro with estimated heading to avoid pose jump
            if (!prevGyroConnected) {
                Pose2d estimatedPose = poseEstimator.getEstimatedPosition();
                gyro.setHeading(estimatedPose.getRotation());
                poseEstimator.resetPosition(gyro.getHeading(), currentModulePositions, estimatedPose);
            }

            currentHeading = gyro.getHeading();
        } else {
            // On gyro disconnect: begin integrating wheel motion from the most recent pose
            if (prevGyroConnected) {
                estimatedPoseWithoutGyro = poseEstimator.getEstimatedPosition();
            }

            // Convert each wheel's distance change and current angle into a module delta
            SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[currentModulePositions.length];
            for (int index = 0; index < currentModulePositions.length; index++) {
                SwerveModulePosition current = currentModulePositions[index];
                SwerveModulePosition previous = prevModulePositions[index];
                moduleDeltas[index] = new SwerveModulePosition(
                    current.distanceMeters - previous.distanceMeters, current.angle);
            }

            // Solve and integrate the chassis motion, used to update heading estimation
            Twist2d twist = DriveConstants.kDriveKinematics.toTwist2d(moduleDeltas);
            estimatedPoseWithoutGyro = estimatedPoseWithoutGyro.exp(twist);
            currentHeading = estimatedPoseWithoutGyro.getRotation();
        }

        // Update the estimated pose
        poseEstimator.update(currentHeading, currentModulePositions);

        // Add vision measurements to the pose estimator
        for (VisionSubsystem.VisionMeasurement measurement : visionSubsystem.getVisionMeasurements()) {
            poseEstimator.addVisionMeasurement(measurement.pose(), measurement.timestampSeconds(),
                    measurement.standardDeviations());
        }

        // Keep each sensor's latest accepted pose as a separately named field object.
        for (VisionSubsystem.VisionPose visionPose : visionSubsystem.getLatestVisionPoses().values()) {
            FieldObject2d fieldObject = visionFieldObjects.computeIfAbsent(visionPose.sourceName(),
                    sourceName -> field.getObject("Vision - " + sourceName));
            fieldObject.setPose(visionPose.pose());
        }

        // Sync fallback pose and heading with vision-corrected pose
        if (!gyro.isConnected()) {
            estimatedPoseWithoutGyro = poseEstimator.getEstimatedPosition();
            currentHeading = estimatedPoseWithoutGyro.getRotation();
        }

        // Logging and visualization
        field.setRobotPose(getPose());
        SmartDashboard.putNumber("heading", getHeading().getDegrees());
        SmartDashboard.putData("Field", field);

        // Save current state for the next periodic call
        prevModulePositions = currentModulePositions;
        prevGyroConnected = gyro.isConnected();
    }

    /**
     * Configures PathPlanner with this drivetrain's pose, speed, and output callbacks.
     */
    private void configurePathPlanner() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(this::getPose, this::resetOdometry, this::getRobotRelativeSpeeds,
                    (speeds, feedforwards) -> driveRobotRelative(speeds),
                    new PPHolonomicDriveController(kTranslationController, kThetaController), config,
                    this::isRedAlliance, this);
            pathPlannerConfigured = true;
        } catch (Exception exception) {
            DriverStation.reportError(
                    "PathPlanner configuration failed. Configure the robot in PathPlanner and deploy " +
                        "src/main/deploy/pathplanner/settings.json. " + exception.getMessage(),
                    exception.getStackTrace());
        }
    }

    /**
     * Returns whether PathPlanner was successfully configured.
     *
     * @return true if PathPlanner is ready to load autonomous routines
     */
    public boolean isPathPlannerConfigured() {
        return pathPlannerConfigured;
    }

    /**
     * Returns whether the robot is on the red alliance. WPILib's field coordinates use the blue
     * alliance side as the fixed origin, so red-alliance paths are flipped and field-relative
     * driving uses a 180-degree heading offset. See the
     * <a href="https://pathplanner.dev/pplib-getting-started.html">PathPlanner AutoBuilder docs</a>.
     *
     * @return true if the Driver Station reports the red alliance
     */
    public boolean isRedAlliance() {
        return DriverStation.getAlliance().map(alliance -> alliance == DriverStation.Alliance.Red)
                .orElse(false);
    }

    /**
     * Returns the current positions of all swerve modules.
     *
     * @return An array of SwerveModulePosition objects representing the positions of each module.
     */
    private SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] { frontLeft.getPosition(), frontRight.getPosition(),
                rearLeft.getPosition(), rearRight.getPosition() };
    }

    /**
     * Returns the currently-estimated pose of the robot.
     *
     * <p>The pose uses WPILib's blue-origin field coordinate system on both alliances.
     *
     * @return The robot pose in blue-origin field coordinates.
     */
    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    /**
     * Resets the odometry to the specified pose.
     *
     * @param pose The robot pose in WPILib's blue-origin field coordinate system.
     */
    public void resetOdometry(Pose2d pose) {
        currentModulePositions = getModulePositions();
        prevModulePositions = currentModulePositions;
        currentHeading = gyro.isConnected() ? gyro.getHeading() : pose.getRotation(); // Use gyro heading if available, otherwise use provided pose rotation
        estimatedPoseWithoutGyro = pose;
        poseEstimator.resetPosition(currentHeading, currentModulePositions, pose);
    }

    /**
     * Method to drive the robot using joystick info.
     *
     * @param xSpeed        Normalized forward speed in robot-relative mode, or
     *                      alliance-frame +X speed in field-relative mode.
     * @param ySpeed        Normalized lateral speed in robot-relative mode, or
     *                      alliance-frame +Y speed in field-relative mode.
     * @param rot           Angular rate of the robot.
     * @param fieldRelative Whether translation inputs are relative to the field.
     *                      When true, inputs are alliance-relative (forward is away
     *                      from the driver station); robot heading and poses remain
     *                      in blue-origin field coordinates.
     */
    public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
        // Convert the commanded speeds into the correct units for the drivetrain
        double xSpeedDelivered = xSpeed * speedModifier * DriveConstants.kMaxSpeedMetersPerSecond;
        double ySpeedDelivered = ySpeed * speedModifier * DriveConstants.kMaxSpeedMetersPerSecond;
        double rotDelivered = rot * DriveConstants.kMaxAngularSpeed;

        var swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(fieldRelative
                ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered,
                        getFieldRelativeHeading())
                : new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered));
        setModuleStates(swerveModuleStates);
    }

    /**
     * Returns measured robot-relative chassis speeds in meters per second and radians per second.
     * PathPlanner uses this to read the drivetrain's current speeds.
     */
    public ChassisSpeeds getRobotRelativeSpeeds() {
        return DriveConstants.kDriveKinematics.toChassisSpeeds(frontLeft.getState(), frontRight.getState(),
                rearLeft.getState(), rearRight.getState());
    }

    /**
     * Drives with robot-relative chassis speeds in real-world units: meters per second and radians
     * per second. PathPlanner uses this as its output callback; do not normalize these values like
     * joystick inputs passed to {@link #drive(double, double, double, boolean)}.
     */
    public void driveRobotRelative(ChassisSpeeds speeds) {
        SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);
        setModuleStates(states);
    }

    /**
     * Sets the wheels into an X formation to prevent movement.
     */
    public void setX() {
        frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
        frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
        rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
        rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    }

    /**
     * Sets the swerve ModuleStates.
     *
     * @param desiredStates The desired SwerveModule states.
     */
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
        frontLeft.setDesiredState(desiredStates[0]);
        frontRight.setDesiredState(desiredStates[1]);
        rearLeft.setDesiredState(desiredStates[2]);
        rearRight.setDesiredState(desiredStates[3]);
    }

    /**
     * Resets the drive encoders to currently read a position of 0.
     */
    public void resetEncoders() {
        frontLeft.resetEncoders();
        rearLeft.resetEncoders();
        frontRight.resetEncoders();
        rearRight.resetEncoders();
        currentModulePositions = getModulePositions();
        prevModulePositions = currentModulePositions;
        poseEstimator.resetPosition(currentHeading, currentModulePositions,
                poseEstimator.getEstimatedPosition());
    }

    /**
     * Zeroes the heading of the robot.
     */
    public void zeroHeading() {
        if (gyro.isConnected()) {
            gyro.zeroHeading();
            currentHeading = gyro.getHeading();
        } else {
            Pose2d zeroedPose = new Pose2d(poseEstimator.getEstimatedPosition().getTranslation(),
                new Rotation2d());
            currentModulePositions = getModulePositions();
            prevModulePositions = currentModulePositions;
            currentHeading = zeroedPose.getRotation();
            estimatedPoseWithoutGyro = zeroedPose;
            poseEstimator.resetPosition(currentHeading, currentModulePositions, zeroedPose);
        }
    }

    /**
     * Returns the heading of the robot.
     *
     * @return the robot's heading in the blue-origin field coordinate system (not adjusted for alliance).
     */
    public Rotation2d getHeading() {
        return currentHeading;
    }

    /**
     * Returns the heading used to convert alliance-relative driver inputs into
     * robot-relative speeds.
     *
     * <p>This matches the robot's blue-origin field heading on blue and adds 180
     * degrees on red so pushing the stick away from the driver station drives away
     * from that alliance wall. Do not use this heading for poses or odometry.
     *
     * @return The robot's alliance-relative heading
     */
    public Rotation2d getFieldRelativeHeading() {
        if (isRedAlliance()) {
            return currentHeading.plus(Rotation2d.fromDegrees(180));
        } else {
            return currentHeading;
        }
    }

    /**
     * Returns the turn rate of the robot.
     *
     * @return The turn rate of the robot, in degrees per second
     */
    public double getTurnRate() {
        return gyro.isConnected() ? gyro.getTurnRate().in(DegreesPerSecond) : 0.0;
    }

    /**
     * Sets the speed modifier for the drive function.
     *
     * @param modifier The speed modifier (0.0 to 1.0)
     */
    public void setSpeedModifier(double modifier) {
        speedModifier = MathUtil.clamp(modifier, 0.0, 1.0);
    }
}