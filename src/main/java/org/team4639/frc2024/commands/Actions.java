/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.*;
import lombok.Builder;
import org.team4639.frc2024.FieldConstants;
import org.team4639.frc2024.RobotState;
import org.team4639.frc2024.commands.factory.DriveCommands;
import org.team4639.frc2024.commands.factory.SuperstructureCommands;
import org.team4639.frc2024.subsystems.backintake.BackIntake;
import org.team4639.frc2024.subsystems.drive.Drive;
import org.team4639.frc2024.subsystems.frontintake.FrontIntake;
import org.team4639.frc2024.subsystems.pivot.Pivot;
import org.team4639.frc2024.subsystems.shooter.Shooter;

import static org.team4639.lib.oi.OI.driver;

@Builder
public class Actions {
    private final Drive drive;
    private final Pivot pivot;
    private final Shooter shooter;
    private final BackIntake backIntake;
    private final FrontIntake frontIntake;

    public Command joystickDrive() {
        return DriveCommands.joystickDriveWithX(
                drive,
                () -> -driver.getLeftY(),
                () -> -driver.getLeftX(),
                () ->
                        Math.pow(Math.abs(driver.getRightX()), 0.75) * (driver.getRightX() > 0 ? -1 : 1));
    }

    public Command idleSuperstructure() {
        return SuperstructureCommands.idle(shooter, pivot, backIntake, frontIntake);
    }

    public Command teleopRequestScoring() {
        return new ParallelCommandGroup(
                DriveCommands.joystickDriveWhileScoring(
                        drive,
                        () -> -driver.getLeftY(),
                        () -> -driver.getLeftX()
                ),
                new SequentialCommandGroup(
                        SuperstructureCommands.scoringSpinup(shooter, pivot)
                                .until(() -> shooter.aboveSetpoint() && pivot.atSetpoint()),
                        new RepeatCommand(
                                new SequentialCommandGroup(
                                        SuperstructureCommands.scoringSpinup(shooter, pivot)
                                                .until(DriveCommands::atScoringGoal),
                                        SuperstructureCommands.score(shooter, pivot, backIntake)
                                                .until(() -> !DriveCommands.atScoringGoal())
                                )
                        )
                )
        );
    }

    public Command teleopRequestAmp() {
        Pose2d destinationPose = new Pose2d(FieldConstants.Amp.ampCenter, Rotation2d.kCW_90deg);
        return new SequentialCommandGroup(
                new ParallelRaceGroup(
                        DriveCommands.PathfindToPose(
                                drive,
                                RobotState.getInstance(),
                                destinationPose,
                                0.5
                        ),
                        SuperstructureCommands.ampPrep(pivot)
                ),
                DriveCommands.PIDToPose(
                        drive,
                        RobotState.getInstance(),
                        destinationPose,
                        0.05
                ),
                new InstantCommand(drive::stopWithX),
                SuperstructureCommands.ampAtPositionPrep(pivot).until(pivot::atSetpoint),
                SuperstructureCommands.amp(shooter, backIntake)
        );
    }

    public Command backIntake() {
        return new SequentialCommandGroup(
                SuperstructureCommands.intakeSetup(pivot).until(pivot::atSetpoint),
                SuperstructureCommands.backIntake(backIntake).until(backIntake::noteStowed)
        );
    }

    public Command frontIntake() {
        return new SequentialCommandGroup(
                SuperstructureCommands.intakeSetup(pivot).until(pivot::atSetpoint),
                SuperstructureCommands.frontIntake(frontIntake, backIntake, shooter).until(backIntake::noteStowed)
        );
    }
}
