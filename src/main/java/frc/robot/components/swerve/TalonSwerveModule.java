package frc.robot.components.swerve;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Configs;
import frc.robot.Constants.ModuleConstants;


/**
 * Swerve module using a TalonFX drive motor and a SPARK MAX turning motor.
 */
public class TalonSwerveModule extends SwerveModule {
    private static final double kTalonDriveGearRatio = 4.71;
    private static final double kPTalonDrive = 0.3;
    private static final double kITalonDrive = 0.0;
    private static final double kDTalonDrive = 0.0;
    private static final int kDrivingMotorCurrentLimit = 65;

    private final TalonFX drivingTalon;
    private final SparkMax turningSpark;
    private final AbsoluteEncoder turningEncoder;
    private final SparkClosedLoopController turningClosedLoopController;

    /**
     * Constructs a TalonFX drive/SPARK MAX turning swerve module.
     *
     * @param drivingCANId CAN ID of the TalonFX drive motor
     * @param turningCANId CAN ID of the turning motor
     * @param chassisAngularOffset chassis angular offset in radians
     */
    public TalonSwerveModule(int drivingCANId, int turningCANId, double chassisAngularOffset) {
        super(chassisAngularOffset);

        drivingTalon = new TalonFX(drivingCANId);
        turningSpark = new SparkMax(turningCANId, MotorType.kBrushless);
        turningEncoder = turningSpark.getAbsoluteEncoder();
        turningClosedLoopController = turningSpark.getClosedLoopController();

        Slot0Configs driveConfigs = new Slot0Configs();
        driveConfigs.kP = kPTalonDrive;
        driveConfigs.kI = kITalonDrive;
        driveConfigs.kD = kDTalonDrive;
        drivingTalon.getConfigurator().apply(driveConfigs);

        CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();
        currentLimits.SupplyCurrentLimit = kDrivingMotorCurrentLimit;
        currentLimits.SupplyCurrentLimitEnable = true;
        drivingTalon.getConfigurator().apply(currentLimits);

        turningSpark.configure(Configs.MAXSwerveModule.turningConfig, ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        drivingTalon.setPosition(0);
    }

    @Override
    public void resetEncoders() {
        drivingTalon.setPosition(0);
    }

    @Override
    protected SwerveModuleState getRawState() {
        double wheelRps = drivingTalon.getVelocity().getValueAsDouble() / kTalonDriveGearRatio;
        double speedMetersPerSecond = wheelRps * ModuleConstants.kWheelCircumferenceMeters;
        return new SwerveModuleState(speedMetersPerSecond, new Rotation2d(turningEncoder.getPosition()));
    }

    @Override
    protected SwerveModulePosition getRawPosition() {
        return new SwerveModulePosition(motorRotationsToMeters(drivingTalon.getPosition().getValueAsDouble()),
            new Rotation2d(turningEncoder.getPosition()));
    }

    @Override
    protected void applyDesiredState(SwerveModuleState correctedDesiredState) {
        VelocityVoltage request = new VelocityVoltage(0).withSlot(0);
        drivingTalon
                .setControl(request.withVelocity(mpsToMotorRps(correctedDesiredState.speedMetersPerSecond)));
        turningClosedLoopController.setSetpoint(correctedDesiredState.angle.getRadians(),
                ControlType.kPosition);
    }

    /**
     * Converts wheel speed in meters per second to TalonFX motor rotations per
     * second, accounting for the drive gear ratio.
     *
     * @param wheelMps wheel speed in meters per second
     * @return TalonFX motor speed in rotations per second
     */
    private static double mpsToMotorRps(double wheelMps) {
        double wheelRps = wheelMps / ModuleConstants.kWheelCircumferenceMeters;
        return wheelRps * kTalonDriveGearRatio;
    }

    /**
     * Converts TalonFX motor rotations to wheel distance in meters, accounting
     * for the drive gear ratio.
     *
     * @param motorRotations TalonFX motor rotations
     * @return wheel distance in meters
     */
    private static double motorRotationsToMeters(double motorRotations) {
        double wheelRotations = motorRotations / kTalonDriveGearRatio;
        return wheelRotations * ModuleConstants.kWheelCircumferenceMeters;
    }
}
