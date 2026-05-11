/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.constants.modeloffsets;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Distance;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

public class ShooterOffsets {
    public static final Translation3d originToShooterPivotPoint = new Translation3d(-Units.inchesToMeters(12), 0, Units.inchesToMeters(5.577574));
    public static final Translation3d homedShooterPivotPointToAmpPivotPoint = new Translation3d(Units.inchesToMeters(21.611061), 0, Units.inchesToMeters(2.570839));
    public static final Translation3d originToAmpBarPivotPoint = new Translation3d(-Units.inchesToMeters(14.625), 0, Units.inchesToMeters(10.75));
    public static final Distance ampBarLength = Inches.of(22.634937);
    public static final Translation3d ampPivotPointToAmpBarPivotPoint = new Translation3d(-Units.inchesToMeters(2.502277), 0, Units.inchesToMeters(2.359826));
    public static final Distance ampPivotPointToAmpBarPivotPointDistance = Meters.of(ampPivotPointToAmpBarPivotPoint.getNorm());

    /**
     * @param shooterRotationFromHome shooter rotations from home position, positive direction is up
     * @return {global amp rotation, global amp bar rotation} from initial position
     */
    // calculations in meters
    public static Rotation2d[] getAmpComponentRotationsGlobal(Rotation2d shooterRotationFromHome) {
        Rotation3d shooterRotation3d = new Rotation3d(0, shooterRotationFromHome.getRadians(), 0);
        Translation3d finalAmpPivotPoint = homedShooterPivotPointToAmpPivotPoint.rotateBy(shooterRotation3d).plus(originToShooterPivotPoint);
        double ampBarLengthMeters = ampBarLength.in(Meters);
        double ampPivotPointToAmpBarPivotPointDistanceMeters = ampPivotPointToAmpBarPivotPointDistance.in(Meters);
        double d = originToAmpBarPivotPoint.getDistance(finalAmpPivotPoint);
        double a = (Math.pow(ampBarLengthMeters, 2) - Math.pow(ampPivotPointToAmpBarPivotPointDistanceMeters, 2) + Math.pow(d, 2)) / (2 * d);
        double h = Math.sqrt(Math.pow(ampBarLengthMeters, 2) - Math.pow(a, 2));
        double x0 = originToAmpBarPivotPoint.getX();
        double y0 = originToAmpBarPivotPoint.getZ();
        double x1 = finalAmpPivotPoint.getX();
        double y1 = finalAmpPivotPoint.getZ();
        double x2 = x0 + a * (x1 - x0) / d;
        double y2 = y0 + a * (y1 - y0) / d;
        double rx = -h * (y1 - y0) / d;
        double ry = h * (x1 - x0) / d;
        double x3 = x2 + rx;
        double y3 = y2 + ry;
        Translation3d finalAmpBarPivotPoint = new Translation3d(x3, 0, y3);
        Translation3d finalAmpPivotPointToAmpBarPivotPoint = finalAmpBarPivotPoint.minus(finalAmpPivotPoint);
        Rotation2d finalAmpRotation = new Rotation2d(finalAmpPivotPointToAmpBarPivotPoint.getZ(), finalAmpPivotPointToAmpBarPivotPoint.getX());
        Rotation2d initialAmpRotation = new Rotation2d(ampPivotPointToAmpBarPivotPoint.getZ(), ampPivotPointToAmpBarPivotPoint.getX());
        Rotation2d globalAmpRotation = finalAmpRotation.minus(initialAmpRotation);
        Translation3d finalAmpBarTranslation = finalAmpBarPivotPoint.minus(originToAmpBarPivotPoint);
        Translation3d initialAmpBarTranslation = originToShooterPivotPoint.plus(homedShooterPivotPointToAmpPivotPoint).plus(ampPivotPointToAmpBarPivotPoint).minus(originToAmpBarPivotPoint);
        Rotation2d finalAmpBarRotation = new Rotation2d(finalAmpBarTranslation.getZ(), finalAmpBarTranslation.getX());
        Rotation2d initialAmpBarRotation = new Rotation2d(initialAmpBarTranslation.getZ(), initialAmpBarTranslation.getX());
        Rotation2d globalAmpBarRotation = finalAmpBarRotation.minus(initialAmpBarRotation);
        return new Rotation2d[] {globalAmpRotation, globalAmpBarRotation};
    }

    /**
     * @param shooterRotationFromHome shooter rotation from home position
     * @return {final shooter pose, final amp pose, final amp bar pose}
     */
    public static Pose3d[] getComponentPoses(Rotation2d shooterRotationFromHome) {
        Rotation3d shooterRotation3d = new Rotation3d(0, shooterRotationFromHome.getRadians(), 0);
        Rotation2d[] ampComponentRotations = getAmpComponentRotationsGlobal(shooterRotationFromHome);
        Rotation3d ampGlobalRotation = new Rotation3d(0, ampComponentRotations[0].getRadians(), 0);
        Rotation3d ampBarGlobalRotation = new Rotation3d(0, ampComponentRotations[1].getRadians(), 0);
        Pose3d initialShooterPose = new Pose3d(), initialAmpBarPose = new Pose3d();
        Pose3d finalShooterPose = initialShooterPose.rotateAround(originToShooterPivotPoint, shooterRotation3d);
        Pose3d finalAmpBarPose = initialAmpBarPose.rotateAround(originToAmpBarPivotPoint, ampBarGlobalRotation);
        Translation3d initialAmpTranslation = new Translation3d();
        Translation3d rotatedAmpTranslation = initialAmpTranslation.rotateAround(originToShooterPivotPoint, shooterRotation3d);
        Pose3d rotatedAmpPose = new Pose3d(rotatedAmpTranslation, new Rotation3d());
        Translation3d ampRotatePoint = originToShooterPivotPoint.plus(homedShooterPivotPointToAmpPivotPoint).rotateAround(originToShooterPivotPoint, shooterRotation3d);
        Pose3d finalAmpPose = rotatedAmpPose.rotateAround(ampRotatePoint, ampGlobalRotation);
        return new Pose3d[] {finalShooterPose, finalAmpPose, finalAmpBarPose};
    }
}
