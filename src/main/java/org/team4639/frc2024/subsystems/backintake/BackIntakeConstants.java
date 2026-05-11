/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.backintake;

import org.team4639.lib.util.LoggedTunableNumber;

public class BackIntakeConstants {
    public static final double MOTOR_TO_ROLLER_REDUCTION = 12.0 / 26.0;
    public static final double NOTE_RANGE_DETECTION_THRESHOLD_METERS = 0.15;

    public static final LoggedTunableNumber BACK_INTAKE_MECHANISM_RPS = new LoggedTunableNumber("Intake RPS", 35);
    public static final LoggedTunableNumber BACK_INTAKE_FEEDING_RPS = new LoggedTunableNumber("Feeding RPS", 20);
}
