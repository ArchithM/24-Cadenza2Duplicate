/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import lombok.Builder;
import org.team4639.frc2024.commands.factory.DriveCommands;
import org.team4639.frc2024.commands.factory.SuperstructureCommands;
import org.team4639.frc2024.subsystems.drive.Drive;
import org.team4639.frc2024.subsystems.pivot.Pivot;
import org.team4639.frc2024.subsystems.shooter.Shooter;

import static org.team4639.lib.oi.OI.driver;

@Builder
public class Actions {
    private final Drive drive;
    private final Pivot pivot;
    private final Shooter shooter;

    public Command joystickDrive() {
        return DriveCommands.joystickDriveWithX(
                drive,
                () -> -driver.getLeftY(),
                () -> -driver.getLeftX(),
                () ->
                        Math.pow(Math.abs(driver.getRightX()), 0.75) * (driver.getRightX() > 0 ? -1 : 1));
    }

    public Command idleSuperstructure() {
        return SuperstructureCommands.idle(shooter, pivot);
    }

}
