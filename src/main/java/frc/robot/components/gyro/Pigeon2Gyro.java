package frc.robot.components.gyro;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants.DriveConstants;


/**
 * Gyro implementation for the CTRE Pigeon 2 IMU using Phoenix 6.
 */
public class Pigeon2Gyro extends Gyro {
    private final Pigeon2 pigeon;
    private Rotation2d lastHeading = new Rotation2d();

    public Pigeon2Gyro(int canId) {
        pigeon = new Pigeon2(canId);
    }

    @Override
    public void update() {
        AngularVelocity turnRate = Units.DegreesPerSecond.of(0.0);

        if (!pigeon.isConnected()) {
            updateInputs(false, lastHeading, turnRate);
            return;
        }

        var yaw = pigeon.getYaw();
        var angularVelocity = pigeon.getAngularVelocityZWorld();
        if (!yaw.getStatus().isOK() || !angularVelocity.getStatus().isOK()) {
            updateInputs(false, lastHeading, turnRate);
            return;
        }

        lastHeading = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        turnRate = Units.DegreesPerSecond
                .of(angularVelocity.getValueAsDouble() * DriveConstants.kGyroDirection);
        updateInputs(true, lastHeading, turnRate);
    }
}
