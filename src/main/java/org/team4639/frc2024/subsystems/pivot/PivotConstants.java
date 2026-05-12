/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.pivot;

import edu.wpi.first.math.util.Units;

public class PivotConstants {
    public static final double FULL_EXTENSION_ROTOR_ROTATIONS = 9.0 * 2 * 8 * 95 / 360;
    public static final double MOTOR_TO_PIVOT_REDUCTION = 8 * 2 * 9;

    public static final double MIN_LAUNCH_DEGREES = 0;
    public static final double MAX_LAUNCH_DEGREES = 95;

    public static final double TOLERANCE_MECHANISM_ROTATIONS = Units.degreesToRotations(1);
    public static final double TOLERANCE_MECHANISM_ROTATIONS_PER_SECOND = Units.degreesToRotations(3);

    public static final double HOME_VOLTAGE = -1.0;
    public static final double HOME_CURRENT_THRESHOLD = 19.0;
}
