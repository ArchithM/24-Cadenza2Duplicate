/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.shooter;

import org.team4639.lib.util.LoggedTunableNumber;

public class ShooterConstants {
    public static final double MOTOR_TO_DRUM_REDUCTION = 16.0 / 18.0;
    public static final double SHOOTING_RPM_TOLERANCE = 50;

    public static final LoggedTunableNumber FRONT_INTAKE_MECHANISM_RPS = new LoggedTunableNumber("Shooter Intake RPS", 20);
    public static final LoggedTunableNumber AMP_MECHANISM_RPS = new LoggedTunableNumber("Amp RPS", 20);
}
