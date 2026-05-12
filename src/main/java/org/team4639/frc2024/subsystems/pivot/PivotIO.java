/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.pivot;

import org.littletonrobotics.junction.AutoLog;

public interface PivotIO {
    default void setSetpointMechanismRotations(double mechanismRotations) {
    }

    default void setVoltage(double volts) {
    }

    default void setSetpointMechanismRotations(double mechanismRotations, double mechanismRotationsPerSecond) {}

    default void updateInputs(PivotIOInputs inputs) {
    }

    default void setPositionMechanismRotations(double mechanismRotations) {
    }

    @AutoLog
    class PivotIOInputs {
        public boolean leftConnected = true;
        public double leftVolts = 0.0;
        public double leftAmps = 0.0;
        public double leftCelsius = 0.0;
        public double leftMechanismRotations = 0.0;
        public double leftMechanismRotationsPerSecond = 0.0;

        public boolean rightConnected = true;
        public double rightVolts = 0.0;
        public double rightAmps = 0.0;
        public double rightCelsius = 0.0;
        public double rightMechanismRotations = 0.0;
        public double rightMechanismRotationsPerSecond = 0.0;
    }
}
