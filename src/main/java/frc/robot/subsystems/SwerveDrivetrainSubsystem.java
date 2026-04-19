package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Microseconds;

import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.kauaibots.subsystems.poseestimator.PoseEstimatorSubsystem;

public class SwerveDrivetrainSubsystem implements Subsystem {
    CommandSwerveDrivetrain encapsulatedDrivetrain;
    private final PoseEstimatorSubsystem poseEstimator;
    private final PoseEstimatorSubsystem.PredictedFusedState predictedState =
            new PoseEstimatorSubsystem.PredictedFusedState();

    public SwerveDrivetrainSubsystem(CommandSwerveDrivetrain encapsulate, PoseEstimatorSubsystem poseEstimator) {
        encapsulatedDrivetrain = encapsulate;
        this.poseEstimator = poseEstimator;
        CommandScheduler.getInstance().registerSubsystem(this);
    }

    @Override
    public void periodic() {
        boolean hasPredictedState = poseEstimator.getPredictedFusedState(0.0, predictedState);
        if (hasPredictedState) {
            Pose2d retrievedPose = new Pose2d(
                    predictedState.xMeters,
                    predictedState.yMeters,
                    Rotation2d.fromRadians(predictedState.headingRadians));
            encapsulatedDrivetrain.addVisionMeasurement(
                    retrievedPose,
                    Microseconds.of(predictedState.timestampMicros));
        }
    }
    
    public void applyRequest(Supplier<SwerveRequest> request) {
        encapsulatedDrivetrain.applyRequest(request);
    }

    public CommandSwerveDrivetrain getEncapsulate() {
        return encapsulatedDrivetrain;
    }
}
