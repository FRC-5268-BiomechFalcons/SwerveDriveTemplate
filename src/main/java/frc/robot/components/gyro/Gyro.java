package frc.robot.components.gyro;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;


/**
 * Hardware-independent base class for a robot gyro. Maintains heading offset internally
 * so hardware implementations do not need to support arbitrary heading changes.
 */
public abstract class Gyro {
    private boolean connected;
    private Rotation2d rawHeading = new Rotation2d();
    private AngularVelocity turnRate = Units.DegreesPerSecond.of(0.0);
    private Rotation2d headingOffset = new Rotation2d();

    /**
     * Reads the latest data from the gyro hardware. Internally, this should call
     * {@link #updateInputs(boolean, Rotation2d, AngularVelocity)} with the new data.
     */
    public abstract void update();

    /**
     * Stores a newly sampled set of gyro data for the public accessors.
     */
    protected final void updateInputs(boolean connected, Rotation2d rawHeading, AngularVelocity turnRate) {
        this.connected = connected;
        this.rawHeading = rawHeading;
        this.turnRate = turnRate;
    }

    /**
    * True if the gyro is connected and available, false otherwise.
    */
    public final boolean isConnected() {
        return connected;
    }

    /**
    * Returns the current robot heading.
    */
    public final Rotation2d getHeading() {
        return rawHeading.plus(headingOffset);
    }

    /**
     * Marks the current robot heading as the provided value.
     * 
     * <p>This is useful for resetting the robot heading to a known value,
     * such as when the robot is placed on the field.</p>
     */
    public final void setHeading(Rotation2d heading) {
        headingOffset = heading.minus(rawHeading);
    }

    /**
     * Marks the current robot heading as zero. This is equivalent to calling
     * {@link #setHeading(Rotation2d)} with a zero rotation.
     */
    public final void zeroHeading() {
        setHeading(new Rotation2d());
    }

    /**
     * Returns the robot's current angular velocity.
     */
    public final AngularVelocity getTurnRate() {
        return turnRate;
    }
}
