package org.firstinspires.ftc.teamcode;

import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.wpilib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.wpilib.geometry.Rotation2d;

public class ConversionUtil {

    public static Pose2d pedroToWPI(Pose pose) {
        return new Pose2d(pose.getX(), pose.getY(), new Rotation2d(pose.getHeading()));
    }

    public static Pose WPIToPedro(Pose2d pose){
        return new Pose(pose.getX(), pose.getY(), pose.getRotation().getRadians());
    }
}
