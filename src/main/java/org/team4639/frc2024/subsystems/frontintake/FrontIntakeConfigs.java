/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.frontintake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.team4639.frc2024.Constants;

public class FrontIntakeConfigs {
    public static final TalonFXConfiguration leftConfig = getIntakeConfig();

    private static TalonFXConfiguration getIntakeConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLowerTime = 1;
        config.CurrentLimits.SupplyCurrentLowerLimit = 20;
        config.CurrentLimits.StatorCurrentLimit = 40;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        config.Feedback.SensorToMechanismRatio = 1.0 / FrontIntakeConstants.MOTOR_TO_ROLLER_REDUCTION;

        config.Audio.BeepOnConfig = false;

        config.Slot0.kP = 0;
        config.Slot0.kI = 0;
        config.Slot0.kD = 0;
        config.Slot0.kS = 0;
        config.Slot0.kV = Constants.RobotConstants.THEORETICAL_X60_KV / FrontIntakeConstants.MOTOR_TO_ROLLER_REDUCTION;
        config.Slot0.kA = 0;

        return config;
    }
}
