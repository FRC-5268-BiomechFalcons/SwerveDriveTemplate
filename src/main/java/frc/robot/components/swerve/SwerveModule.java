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
     * Resets the drive encoder distance to zero.
     */
    public abstract void resetEncoders();

    /**
     * Returns the module state using the hardware's raw coordinate frame.
     *
     * @return raw module state with the angle in the encoder coordinate frame
     */
    protected abstract SwerveModuleState getRawState();

    /**
     * Returns the module position using the hardware's raw coordinate frame.
     *
     * @return raw module position with the angle in the encoder coordinate frame
     */
    protected abstract SwerveModulePosition getRawPosition();

    /**
     * Applies a desired state after chassis offset correction and optimization.
     *
     * @param correctedDesiredState desired state in the hardware coordinate frame
     */
    protected abstract void applyDesiredState(SwerveModuleState correctedDesiredState);
}
