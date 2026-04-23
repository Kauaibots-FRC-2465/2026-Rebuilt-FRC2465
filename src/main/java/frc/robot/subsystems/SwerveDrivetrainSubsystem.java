package frc.robot.subsystems;

import java.util.Objects;
import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.kauaibots.subsystems.poseestimator.PoseEstimatorSubsystem;

public class SwerveDrivetrainSubsystem implements Subsystem {
    private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.kZero;
    private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;

    private final CommandSwerveDrivetrain encapsulatedDrivetrain;
    private final PoseEstimatorSubsystem poseEstimator;
    private final PoseEstimatorSubsystem.PredictedFusedState predictedState =
            new PoseEstimatorSubsystem.PredictedFusedState();
    private Rotation2d driverPerspectiveOffset = Rotation2d.kZero;

    public SwerveDrivetrainSubsystem(CommandSwerveDrivetrain encapsulate, PoseEstimatorSubsystem poseEstimator) {
        encapsulatedDrivetrain = Objects.requireNonNull(encapsulate, "encapsulate must not be null");
        this.poseEstimator = Objects.requireNonNull(poseEstimator, "poseEstimator must not be null");
        CommandScheduler.getInstance().registerSubsystem(this);
        setDefaultCommand(run(this::syncDriverPerspectiveForward).ignoringDisable(true));
    }

    @Override
    public void periodic() {
        boolean hasPredictedState = poseEstimator.getPredictedFusedState(0.0, predictedState);
        if (hasPredictedState) {
            Pose2d retrievedPose = new Pose2d(
                    predictedState.xMeters,
                    predictedState.yMeters,
                    Rotation2d.fromRadians(predictedState.headingRadians));
            addVisionMeasurementFpgaTimestampMicros(retrievedPose, predictedState.timestampMicros);
        }
    }

    public void applyRequest(Supplier<SwerveRequest> request) {
        encapsulatedDrivetrain.applyRequest(request);
    }

    public Command sysIdRotationQuasistatic(SysIdRoutine.Direction direction) {
        return encapsulatedDrivetrain.m_sysIdRoutineRotation.quasistatic(direction);
    }

    public Command sysIdRotationDynamic(SysIdRoutine.Direction direction) {
        return encapsulatedDrivetrain.m_sysIdRoutineRotation.dynamic(direction);
    }

    public void addVisionMeasurementFpgaTimestampMicros(Pose2d visionRobotPoseMeters, long fpgaTimestampMicros) {
        encapsulatedDrivetrain.addVisionMeasurement(visionRobotPoseMeters, fpgaTimestampMicros / 1_000_000.0);
    }

    public void setDriverPerspectiveOffset(Rotation2d offset) {
        driverPerspectiveOffset = offset == null ? Rotation2d.kZero : offset;
        syncDriverPerspectiveForward();
    }

    public Rotation2d getDriverPerspectiveOffset() {
        return driverPerspectiveOffset;
    }

    public Rotation2d getDriverPerspectiveForward() {
        return getAlliancePerspectiveForward().plus(driverPerspectiveOffset);
    }

    public void seedDriverPerspectiveToHeading(Rotation2d fieldHeading) {
        if (fieldHeading == null) {
            return;
        }
        driverPerspectiveOffset = fieldHeading.minus(getAlliancePerspectiveForward());
        syncDriverPerspectiveForward();
    }

    private Rotation2d getAlliancePerspectiveForward() {
        return DriverStation.getAlliance()
                .map(allianceColor ->
                        allianceColor == Alliance.Red
                                ? kRedAlliancePerspectiveRotation
                                : kBlueAlliancePerspectiveRotation)
                .orElse(kBlueAlliancePerspectiveRotation);
    }

    private void syncDriverPerspectiveForward() {
        encapsulatedDrivetrain.setOperatorPerspectiveForward(getDriverPerspectiveForward());
    }

    public CommandSwerveDrivetrain getEncapsulate() {
        return encapsulatedDrivetrain;
    }
}
