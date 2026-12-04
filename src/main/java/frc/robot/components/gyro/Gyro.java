package frc.robot.components.gyro;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;


/**
 * Hardware-independent interface for a robot gyro.
 */
public interface Gyro {
    /**
    * Returns whether the gyro is connected and available.
    */
    boolean isConnected();

    /**
    * Returns the robot heading.
    */
    Rotation2d getHeading();

    /**
     * Sets the robot heading without requiring the hardware sensor to support
     * arbitrary heading changes.
     */
    void setHeading(Rotation2d heading);

    /**
     * Sets the robot heading to zero.
     */
    default void zeroHeading() {
        setHeading(new Rotation2d());
    }

    /**
     * Returns the robot's angular velocity.
     */
    AngularVelocity getTurnRate();
}
