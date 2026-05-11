/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.frontintake;

import org.littletonrobotics.junction.AutoLog;

public interface FrontIntakeIO {
    @AutoLog
    class FrontIntakeIOInputs {
        public double volts;
        public double amps;
        public double celsius;
        public double mechanismRotationsPerSecond;
        public double mechanismRotations;
        public boolean connected;
    }

    default void setVoltage(double volts) {
    }

    default void setSetpointMechanismRotationsPerSecond(double mechanismRotationsPerSecond) {
    }

    default void updateInputs(FrontIntakeIOInputs inputs) {
    }
}
