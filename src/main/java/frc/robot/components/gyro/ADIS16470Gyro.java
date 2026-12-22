package frc.robot.components.gyro;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.ADIS16470_IMU.IMUAxis;
import frc.robot.Constants.DriveConstants;


/**
 * Gyro implementation for the ADIS16470 IMU built into the RoboRIO.
 */
public class ADIS16470Gyro extends Gyro {
    private final ADIS16470_IMU imu = new ADIS16470_IMU();
    private Rotation2d lastHeading = new Rotation2d();

    @Override
    public void update() {
        AngularVelocity turnRate = Units.DegreesPerSecond.of(0.0);

        if (!imu.isConnected()) {
            updateInputs(false, lastHeading, turnRate);
            return;
        }

        lastHeading = Rotation2d.fromDegrees(imu.getAngle(IMUAxis.kZ));
        turnRate = Units.DegreesPerSecond.of(imu.getRate(IMUAxis.kZ) * DriveConstants.kGyroDirection);
        updateInputs(true, lastHeading, turnRate);
    }
}
