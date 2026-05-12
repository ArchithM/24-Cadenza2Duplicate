/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.LinearVelocity;
import lombok.Getter;
import lombok.Setter;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.seasonspecific.crescendo2024.Arena2024Crescendo;
import org.ironmaple.simulation.seasonspecific.crescendo2024.NoteOnFly;
import org.littletonrobotics.junction.Logger;
import org.team4639.frc2024.Constants.Mode;
import org.team4639.frc2024.constants.modeloffsets.ShooterOffsets;
import org.team4639.frc2024.subsystems.drive.Drive;
import org.team4639.lib.util.VirtualSubsystem;

import static edu.wpi.first.units.Units.*;

public class SimRobot extends VirtualSubsystem {
    @Getter
    private static volatile SimRobot instance = new SimRobot();

    @Setter
    @Getter
    private SwerveDriveSimulation swerveDriveSimulation = null;

    public static final DriveTrainSimulationConfig mapleSimConfig =
            DriveTrainSimulationConfig.Default()
                    .withRobotMass(Kilograms.of(Constants.RobotConstants.ROBOT_MASS_KG))
                    .withCustomModuleTranslations(Drive.getModuleTranslations())
                    .withGyro(COTS.ofPigeon2())
                    .withSwerveModule(
                            COTS.ofMark4i(
                                    DCMotor.getKrakenX60(1),
                                    DCMotor.getKrakenX60(1),
                                    Constants.RobotConstants.WHEEL_COF,
                                    3))
                    .withBumperSize(Inches.of(30), Inches.of(36));

    @Override
    public void periodic() {
        // DO nothing
    }

    @Override
    public void periodicAfterScheduler() {
        if (Constants.currentMode == Mode.SIM) { // Only do if it is simulation AND not replay
            SimulatedArena.getInstance().simulationPeriodic();
            Logger.recordOutput(
                    "Sim/SimulatedDrivetrainPose", swerveDriveSimulation.getSimulatedDriveTrainPose());
            Logger.recordOutput("Sim/Notes", SimulatedArena.getInstance().getGamePiecesArrayByType("Note"));
        }
    }

    public Pose2d getSimPose() {
        return swerveDriveSimulation.getSimulatedDriveTrainPose();
    }

    public void setupDriveSim() {
        this.swerveDriveSimulation =
                new SwerveDriveSimulation(mapleSimConfig, new Pose2d(3, 3, Rotation2d.kZero));
        var arena = new Arena2024Crescendo();
        SimulatedArena.overrideInstance(arena);
        SimulatedArena.getInstance().addDriveTrainSimulation(this.swerveDriveSimulation);
        SimulatedArena.getInstance().resetFieldForAuto();
    }

    public void resetPose(Pose2d pose) {
        this.swerveDriveSimulation.setSimulationWorldPose(pose);
    }

    public void shootNote(Rotation2d pivotMechanismRotations, LinearVelocity velocity) {
        NoteOnFly noteOnFly = new NoteOnFly(
                // Specify the position of the chassis when the note is launched
                swerveDriveSimulation.getSimulatedDriveTrainPose().getTranslation(),
                // Specify the translation of the shooter from the robot center (in the shooter’s reference frame)
                new Translation2d(),
                // Specify the field-relative speed of the chassis, adding it to the initial velocity of the projectile
                swerveDriveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                // The shooter facing direction is the same as the robot’s facing direction
                swerveDriveSimulation.getSimulatedDriveTrainPose().getRotation(),
                // Initial height of the flying note
                Meters.of(ShooterOffsets.getNotePose(pivotMechanismRotations, new Pose2d()).getZ()),
                // The launch speed is proportional to the RPM; assumed to be 16 meters/second at 6000 RPM
                velocity,
                // The angle at which the note is launched
                pivotMechanismRotations.getMeasure()
        );
        noteOnFly.enableBecomeNoteOnFieldAfterTouchGround();
        SimulatedArena.getInstance().addGamePieceProjectile(noteOnFly);
    }
}
