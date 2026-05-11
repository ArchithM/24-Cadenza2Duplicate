/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.commands.factory;

import edu.wpi.first.wpilibj2.command.*;
import lombok.Getter;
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

    public static Command idle(Shooter shooter, Pivot pivot) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    shooter.setWantedState(Shooter.WantedState.IDLE);
                    pivot.setWantedState(Pivot.WantedState.IDLE);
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
}
