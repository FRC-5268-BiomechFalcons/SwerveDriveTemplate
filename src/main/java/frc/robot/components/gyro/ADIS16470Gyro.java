package frc.robot.components.gyro;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.ADIS16470_IMU.IMUAxis;
import frc.robot.Constants.DriveConstants;


/**
 * Gyro implementation for the ADIS16470 IMU built into the RoboRIO.
 */
public class ADIS16470Gyro extends Gyro {
    private final ADIS16470_IMU imu = new ADIS16470_IMU();

    @Override
    public void update() {
        double direction = DriveConstants.kGyroReversed ? -1.0 : 1.0;
        updateInputs(imu.isConnected(), Rotation2d.fromDegrees(imu.getAngle(IMUAxis.kZ)),
                Units.DegreesPerSecond.of(imu.getRate(IMUAxis.kZ) * direction));
    }
}
