package frc.robot.components.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;


/**
 * Hardware-independent interface for a swerve module.
 *
 * <p>The drive subsystem depends only on the public facing functions from this
 * class, allowing different motor configurations to be substituted without changing
 * the drivetrain logic.</p>
 *
 * <p>The chassis frame is shared by the robot, with zero radians pointing forward.
 * A module's encoder frame is local to its steering encoder, whose zero may point in
 * a different direction because of the module's mounting and encoder alignment.
 * {@code chassisAngularOffset} is the encoder-frame angle when the wheel points
 * forward; subtracting it converts an encoder angle to the chassis frame, and adding
 * it converts a chassis angle to the encoder frame.</p>
 */
public abstract class SwerveModule {
    private final Rotation2d chassisAngularOffset;

    /**
     * Constructs a swerve module.
     *
     * @param chassisAngularOffset chassis angular offset in radians
     */
    protected SwerveModule(double chassisAngularOffset) {
        this.chassisAngularOffset = Rotation2d.fromRadians(chassisAngularOffset);
    }

    /**
     * Returns the current state in chassis-relative coordinates.
     */
    public final SwerveModuleState getState() {
        SwerveModuleState rawState = getRawState();
        return new SwerveModuleState(rawState.speedMetersPerSecond,
            rawState.angle.minus(chassisAngularOffset));
    }

    /**
     * Applies a chassis-relative desired state to the module.
     */
    public final void setDesiredState(SwerveModuleState desiredState) {
        SwerveModuleState correctedDesiredState = new SwerveModuleState(desiredState.speedMetersPerSecond,
            desiredState.angle);
        correctedDesiredState.optimize(getState().angle);
        correctedDesiredState.angle = correctedDesiredState.angle.plus(chassisAngularOffset);
        applyDesiredState(correctedDesiredState);
    }

    /**
     * Returns the current position in chassis-relative coordinates.
     */
    public final SwerveModulePosition getPosition() {
        SwerveModulePosition rawPosition = getRawPosition();
        return new SwerveModulePosition(rawPosition.distanceMeters,
            rawPosition.angle.minus(chassisAngularOffset));
    }

    /**
     * Reset the drive encoder distance to zero.
     */
    public abstract void resetEncoders();

    /**
     * Returns the module state in module-relative coordinates.
     *
     * @return raw module state
     */
    protected abstract SwerveModuleState getRawState();

    /**
     * Returns the module position in module-relative coordinates.
     *
     * @return raw module position
     */
    protected abstract SwerveModulePosition getRawPosition();

    /**
     * Applies a desired state in module-relative coordinates.
     *
     * @param correctedDesiredState desired state in the module coordinate frame
     */
    protected abstract void applyDesiredState(SwerveModuleState correctedDesiredState);
}
