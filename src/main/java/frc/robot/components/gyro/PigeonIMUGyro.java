package frc.robot.components.gyro;

import com.ctre.phoenix.ErrorCode;
import com.ctre.phoenix.sensors.PigeonIMU;
import com.ctre.phoenix.sensors.PigeonIMU.PigeonState;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants.DriveConstants;


/**
 * Gyro implementation for the original CTRE Pigeon IMU using Phoenix 5.
 */
public class PigeonIMUGyro extends Gyro {
    private final PigeonIMU pigeon;
    private Rotation2d lastHeading = new Rotation2d();

    public PigeonIMUGyro(int canId) {
        pigeon = new PigeonIMU(canId);
    }

    @Override
    public void update() {
        AngularVelocity turnRate = Units.DegreesPerSecond.of(0.0);

        // If the Pigeon is not ready, default to last heading and zero turn rate
        if (pigeon.getState() != PigeonState.Ready) {
            updateInputs(false, lastHeading, turnRate);
            return;
        }

        // Get raw data from Pigeon IMU. Yaw is in degrees, angular velocity in degrees per second.
        double[] yawPitchRoll = new double[3];
        double[] angularVelocity = new double[3];
        ErrorCode yawStatus = pigeon.getYawPitchRoll(yawPitchRoll);
        ErrorCode rateStatus = pigeon.getRawGyro(angularVelocity);

        // If either call failed, assume gyro disconnected
        if (yawStatus != ErrorCode.OK || rateStatus != ErrorCode.OK) {
            updateInputs(false, lastHeading, turnRate);
            return;
        }

        // If connected, update lastHeading and turnRate
        lastHeading = Rotation2d.fromDegrees(yawPitchRoll[0]);
        turnRate = Units.DegreesPerSecond.of(angularVelocity[2] * DriveConstants.kGyroDirection);
        updateInputs(true, lastHeading, turnRate);
    }
}
