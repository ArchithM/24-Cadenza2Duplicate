/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.commands.factory;

import edu.wpi.first.wpilibj2.command.*;
import lombok.Getter;
import org.team4639.frc2024.subsystems.backintake.BackIntake;
import org.team4639.frc2024.subsystems.frontintake.FrontIntake;
import org.team4639.frc2024.subsystems.pivot.Pivot;
import org.team4639.frc2024.subsystems.shooter.Shooter;

public class SuperstructureCommands {
    @Getter
    private static final SubsystemBase scoringDummy = new SubsystemBase() {};
    @Getter
    private static final SubsystemBase frontIntakeDummy = new SubsystemBase() {};
    @Getter
    private static final SubsystemBase backIntakeDummy = new SubsystemBase() {}; //back intake is also feeder
    @Getter
    private static final SubsystemBase pivotDummy = new SubsystemBase() {};
    @Getter
    private static final SubsystemBase extensionDummy = new SubsystemBase() {};

    public static Command idle(Shooter shooter, Pivot pivot, BackIntake backIntake, FrontIntake frontIntake) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    shooter.setWantedState(Shooter.WantedState.IDLE);
                    pivot.setWantedState(Pivot.WantedState.IDLE);
                    backIntake.setWantedState(BackIntake.WantedState.IDLE);
                    frontIntake.setWantedState(FrontIntake.WantedState.IDLE);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command scoringSpinup(Shooter shooter, Pivot pivot) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    shooter.setWantedState(Shooter.WantedState.SCORING);
                    pivot.setWantedState(Pivot.WantedState.SCORING);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command score(Shooter shooter, Pivot pivot, BackIntake backIntake) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    shooter.setWantedState(Shooter.WantedState.SCORING);
                    pivot.setWantedState(Pivot.WantedState.SCORING);
                    backIntake.setWantedState(BackIntake.WantedState.FEED);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command ampPrep(Pivot pivot) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    pivot.setWantedState(Pivot.WantedState.AMP_PREP);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command ampAtPositionPrep(Pivot pivot) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    pivot.setWantedState(Pivot.WantedState.AMP);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command amp(Shooter shooter, BackIntake backIntake) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    shooter.setWantedState(Shooter.WantedState.AMP);
                    backIntake.setWantedState(BackIntake.WantedState.FEED);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command intakeSetup(Pivot pivot) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    pivot.setWantedState(Pivot.WantedState.IDLE);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command backIntake(BackIntake backIntake) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    backIntake.setWantedState(BackIntake.WantedState.INTAKE);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }

    public static Command frontIntake(FrontIntake frontIntake, BackIntake backIntake, Shooter shooter) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    frontIntake.setWantedState(FrontIntake.WantedState.INTAKE);
                    backIntake.setWantedState(BackIntake.WantedState.FRONT_INTAKE);
                    shooter.setWantedState(Shooter.WantedState.FRONT_INTAKE);
                }, scoringDummy),
                Commands.idle(scoringDummy)
        );
    }
}
