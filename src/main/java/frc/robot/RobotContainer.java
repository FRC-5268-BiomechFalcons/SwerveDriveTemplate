// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.concurrent.atomic.AtomicReference;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.VisionSubsystem;


/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    // The robot's subsystems
    private final DriveSubsystem robotDrive = DriveSubsystem.getInstance();

    // The driver's controller
    CommandXboxController driverController = new CommandXboxController(OIConstants.kDriverControllerPort);

    // The chooser for the autonomous routines
    private final SendableChooser<Command> autoChooser;
    private final AtomicReference<Command> pendingAutoSelection = new AtomicReference<>();

    /**
     * The container for the robot. Contains subsystems, OI devices, and commands.
     */
    public RobotContainer() {
        // Configure the button bindings
        configureButtonBindings();

        // Configure default commands
        robotDrive.setDefaultCommand(
                // The left stick controls translation of the robot.
                // Turning is controlled by the X axis of the right stick.
                new RunCommand(() -> robotDrive.drive(
                        -MathUtil.applyDeadband(driverController.getLeftY(), OIConstants.kDriveDeadband),
                        -MathUtil.applyDeadband(driverController.getLeftX(), OIConstants.kDriveDeadband),
                        -MathUtil.applyDeadband(driverController.getRightX(), OIConstants.kDriveDeadband),
                        true),
                    robotDrive));

        // Sendable chooser for autonomous commands, populate from PathPlanner if available
        if (robotDrive.isPathPlannerConfigured()) {
            autoChooser = AutoBuilder.buildAutoChooser();
        } else {
            autoChooser = new SendableChooser<>();
            autoChooser.setDefaultOption("PathPlanner unavailable", Commands.none());
        }
        autoChooser.onChange(selected -> {
            // Only update the pending auto selection if the robot is disabled
            if (DriverStation.isDisabled()) {
                pendingAutoSelection.set(selected);
            }
        });
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    /**
     * Resets drivetrain odometry and QuestNav to a newly selected PathPlanner auto's starting pose.
     */
    public void resetPosesForSelectedAuto() {
        Command selectedAuto = pendingAutoSelection.getAndSet(null);
        // Ignore no selection or the chooser's Commands.none() option; only real PathPlanner autos have a start pose.
        if (!(selectedAuto instanceof PathPlannerAuto pathPlannerAuto)) {
            return;
        }

        Pose2d startingPose = pathPlannerAuto.getStartingPose();
        if (startingPose == null) {
            return;
        }
        if (robotDrive.isRedAlliance()) {
            startingPose = FlippingUtil.flipFieldPose(startingPose);
        }

        robotDrive.resetOdometry(startingPose);
        VisionSubsystem.getInstance().setRobotPose(startingPose);
    }

    /*
     * Use this method to define your button->command mappings. Buttons can be created by
     * instantiating a {@link edu.wpi.first.wpilibj.GenericHID} or one of its subclasses ({@link
     * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then calling passing it to a
     * {@link JoystickButton}.
     */
    private void configureButtonBindings() {
        // Zero the heading when the right stick is pressed
        driverController.rightStick().onTrue(new RunCommand(() -> robotDrive.zeroHeading(), robotDrive));

        // Reduce the speed of the robot when the left trigger is held
        driverController.leftTrigger()
                .onTrue(new RunCommand(() -> robotDrive.setSpeedModifier(0.5), robotDrive))
                .onFalse(new RunCommand(() -> robotDrive.setSpeedModifier(1.0), robotDrive));
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
