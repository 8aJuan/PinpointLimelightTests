package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.ConversionUtil.*;
import static org.firstinspires.ftc.teamcode.ConversionUtil.pedroToWPI;

import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Vector;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.pinpoint.PinpointKinematics;
import org.firstinspires.ftc.teamcode.pinpoint.PinpointOdometry;
import org.firstinspires.ftc.teamcode.pinpoint.PinpointPoseEstimator;
import org.firstinspires.ftc.teamcode.pinpoint.PinpointPositions;
import org.firstinspires.ftc.teamcode.wpilib.Units;
import org.firstinspires.ftc.teamcode.wpilib.VecBuilder;
import org.firstinspires.ftc.teamcode.wpilib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.wpilib.geometry.Rotation2d;

public class VisionPinpointLocalizer implements Localizer {

    PinpointKinematics kinematics = new PinpointKinematics();
    PinpointOdometry odometry = new PinpointOdometry(kinematics, Rotation2d.kZero, new PinpointPositions(), Pose2d.kZero);
    PinpointPoseEstimator estimator = new PinpointPoseEstimator(odometry,
            VecBuilder.fill(0.05, 0.05, Units.degreesToRadians(5)),
            VecBuilder.fill(0.5, 0.5, Units.degreesToRadians(30))
    );

    Limelight3A ll;
    PinpointLocalizer localizer;

    public VisionPinpointLocalizer(HardwareMap hardwareMap, PinpointLocalizer localizer) {
        this.localizer = localizer;

        ll = hardwareMap.get(Limelight3A.class, "limelight");
    }

    @Override
    public Pose getPose() {
        return WPIToPedro(estimator.getEstimatedPosition());
    }

    @Override
    public Pose getVelocity() {
        return localizer.getVelocity();
    }

    @Override
    public Vector getVelocityVector() {
        return localizer.getVelocityVector();
    }

    @Override
    public void setStartPose(Pose setStart) {
        setPose(setStart);
    }

    @Override
    public void setPose(Pose setPose) {
        estimator.resetPose(pedroToWPI(setPose));
    }

    @Override
    public void update() {
        localizer.update();

        PinpointPositions positions = new PinpointPositions(
                localizer.getPose().getX(),
                localizer.getPose().getY(),
                localizer.getPose().getHeading()
        );

        estimator.update(Rotation2d.fromRadians(localizer.getPose().getHeading()), positions);

        ll.updateRobotOrientation(Units.radiansToDegrees(localizer.getPose().getHeading()));
        LLResult result = ll.getLatestResult();
        if (result != null) {
            if (result.isValid()) {
                Pose3D botpose = result.getBotpose_MT2();

                Pose2d convertedPose = new Pose2d(
                        botpose.getPosition().x * 39.37,
                        botpose.getPosition().y * 39.37,
                        Rotation2d.fromRadians(localizer.getPose().getHeading())
                );

                estimator.setVisionMeasurementStdDevs(VecBuilder.fill(.7, .7, 9999999));
                estimator.addVisionMeasurement(convertedPose, result.getTimestamp());
            }
        }
    }

    @Override
    public double getTotalHeading() {
        return localizer.getTotalHeading();
    }

    @Override
    public double getForwardMultiplier() {
        return localizer.getForwardMultiplier();
    }

    @Override
    public double getLateralMultiplier() {
        return localizer.getLateralMultiplier();
    }

    @Override
    public double getTurningMultiplier() {
        return localizer.getTurningMultiplier();
    }

    @Override
    public void resetIMU() {
        localizer.resetIMU();
        odometry.resetRotation(new Rotation2d());
    }

    @Override
    public double getIMUHeading() {
        return localizer.getIMUHeading();
    }

    @Override
    public boolean isNAN() {
        return localizer.isNAN();
    }
}
