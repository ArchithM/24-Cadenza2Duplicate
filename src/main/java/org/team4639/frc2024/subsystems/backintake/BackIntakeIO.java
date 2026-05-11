/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.backintake;

import org.littletonrobotics.junction.AutoLog;

public interface BackIntakeIO {
    @AutoLog
    class BackIntakeIOInputs {
        public double leftVolts;
        public double leftAmps;
        public double leftCelsius;
        public double leftMechanismRotationsPerSecond;
        public double leftMechanismRotations;

        public double rightVolts;
        public double rightAmps;
        public double rightCelsius;
        public double rightMechanismRotationsPerSecond;
        public double rightMechanismRotations;

        public boolean leftConnected;
        public boolean rightConnected;

        public boolean noteDetected;
        public boolean canRangeConnected;
    }

    default void setVoltage(double volts) {
    }

    default void setSetpointMechanismRotationsPerSecond(double mechanismRotationsPerSecond) {
    }

    default void updateInputs(BackIntakeIOInputs inputs) {
    }
}
