/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.constants.launch;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import org.team4639.frc2024.Constants;
import org.team4639.lib.util.geometry.GeomUtil;

import java.util.AbstractMap;

public class LookupTables {
    private static final double PHASE_DELAY = 0.0;
    private static final double TOF_FUDGE = 1.00;

    public static final double MIN_RPM = 2320.0;
    public static final double MAX_RPM = 3765.0;


    public static final InterpolatingDoubleTreeMap scoringDistanceToRPM =
            InterpolatingDoubleTreeMap.ofEntries(
                    new AbstractMap.SimpleImmutableEntry<>(1.87, MIN_RPM));

    public static final InterpolatingDoubleTreeMap scoringDistanceToHoodDegrees =
            InterpolatingDoubleTreeMap.ofEntries(
                    new AbstractMap.SimpleImmutableEntry<>(1.97, 20.0));

    public static final InterpolatingDoubleTreeMap scoringDistanceToTOF =
            InterpolatingDoubleTreeMap.ofEntries(
                    new AbstractMap.SimpleImmutableEntry<>(1.87, 0.8814285714));

    public static LaunchSetpoint getScoringSetpoint(
            Pose2d currentRobotPose, ChassisSpeeds fieldRelativeChassisSpeeds, Translation2d targetPose) {
        return getLaunchSetpoint(currentRobotPose, fieldRelativeChassisSpeeds, targetPose, scoringDistanceToTOF, scoringDistanceToRPM, scoringDistanceToHoodDegrees);
    }

    private static LaunchSetpoint getLaunchSetpoint(Pose2d currentRobotPose, ChassisSpeeds fieldRelativeChassisSpeeds, Translation2d targetPose, InterpolatingDoubleTreeMap distanceToTOF, InterpolatingDoubleTreeMap distanceToRPM, InterpolatingDoubleTreeMap distanceToHoodDegrees) {
        Pose2d nextEstimatedPose =
                currentRobotPose.exp(
                        ChassisSpeeds.fromFieldRelativeSpeeds(
                                        fieldRelativeChassisSpeeds, currentRobotPose.getRotation())
                                .toTwist2d(PHASE_DELAY));
        ChassisSpeeds drumVelocity =
                GeomUtil.transformVelocity(
                        fieldRelativeChassisSpeeds,
                        Constants.RobotConstants.ORIGIN_TO_DRUM.getTranslation(),
                        currentRobotPose.getRotation());
        Pose2d drumPosition =
                nextEstimatedPose.transformBy(
                        new Transform2d(
                                Constants.RobotConstants.ORIGIN_TO_DRUM.getTranslation(),
                                Rotation2d.kZero));

        double distanceMeters = nextEstimatedPose.getTranslation().getDistance(targetPose);
        double TOF = scoringDistanceToTOF.get(distanceMeters);

        Pose2d lookaheadPose = drumPosition;
        double lookaheadTurretToTargetDistance = distanceMeters;

        for (int i = 0; i < 20; i++) {
            TOF = scoringDistanceToTOF.get(lookaheadTurretToTargetDistance);
            double offsetX = drumVelocity.vxMetersPerSecond * TOF;
            double offsetY = drumVelocity.vyMetersPerSecond * TOF;

            lookaheadPose =
                    new Pose2d(
                            drumPosition.getTranslation().plus(new Translation2d(offsetX, offsetY)),
                            drumPosition.getRotation());
            lookaheadTurretToTargetDistance = targetPose.getDistance(lookaheadPose.getTranslation());
        }

        double drivetrainRotations =
                MathUtil.inputModulus(
                        targetPose.minus(lookaheadPose.getTranslation()).getAngle().getRotations(), 0, 1);
        double drumRPM =
                scoringDistanceToRPM.get(lookaheadTurretToTargetDistance);
        double hoodDegrees = scoringDistanceToHoodDegrees.get(lookaheadTurretToTargetDistance);

        return new LaunchSetpoint(drivetrainRotations, Units.degreesToRotations(hoodDegrees), drumRPM);
    }
}
