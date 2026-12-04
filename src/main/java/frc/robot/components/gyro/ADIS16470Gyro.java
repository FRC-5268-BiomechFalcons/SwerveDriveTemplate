package frc.robot.components.gyro;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.ADIS16470_IMU.IMUAxis;
import frc.robot.Constants.DriveConstants;


/**
 * Gyro implementation for the ADIS16470 IMU.
 */
public class ADIS16470Gyro implements Gyro {
    private final ADIS16470_IMU imu = new ADIS16470_IMU();
    private Rotation2d headingOffset = new Rotation2d();

    @Override
    public Rotation2d getHeading() {
        return getRawHeading().plus(headingOffset);
    }

    @Override
    public void setHeading(Rotation2d heading) {
        headingOffset = heading.minus(getRawHeading());
    }

    @Override
    public AngularVelocity getTurnRate() {
        double direction = DriveConstants.kGyroReversed ? -1.0 : 1.0;
        return Units.DegreesPerSecond.of(imu.getRate(IMUAxis.kZ) * direction);
    }

    @Override
    public boolean isConnected() {
        return imu.isConnected();
    }

    private Rotation2d getRawHeading() {
        return Rotation2d.fromDegrees(imu.getAngle(IMUAxis.kZ));
    }
}
