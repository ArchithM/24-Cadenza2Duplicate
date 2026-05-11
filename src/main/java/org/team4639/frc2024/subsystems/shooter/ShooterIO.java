/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {

    default void setVoltage(double appliedVolts) {}

    default void setSetpointMechanismRPM(double mechanismRPM) {}
    default void setSetpointMechanismRPM(double mechanismRPM, double nextMechanismRPM) {}

    default void updateInputs(ShooterIOInputs inputs) {}

    @AutoLog
    class ShooterIOInputs {
        // top, bottom
        public boolean[] connected = new boolean[2];
        public double[] volts = new double[2];
        public double[] amps = new double[2];
        public double[] celsius = new double[2];
        public double[] mechanismRPMPerSecond = new double[2];
        public double[] mechanismRPM = new double[2];
        public double[] mechanismRotations = new double[2];
    }
}
