/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.backintake;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.UpdateModeValue;
import org.team4639.frc2024.Constants;

public class BackIntakeConfigs {
    public static final TalonFXConfiguration leftConfig = getLeftConfig();
    public static final TalonFXConfiguration rightConfig = getRightConfig();
    public static final CANrangeConfiguration canRangeConfig = getCanRangeConfig();

    private static TalonFXConfiguration getGeneralConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLowerTime = 1;
        config.CurrentLimits.SupplyCurrentLowerLimit = 20;
        config.CurrentLimits.StatorCurrentLimit = 40;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        config.Feedback.SensorToMechanismRatio = 1.0 / BackIntakeConstants.MOTOR_TO_ROLLER_REDUCTION;

        config.Audio.BeepOnConfig = false;

        config.Slot0.kP = 0;
        config.Slot0.kI = 0;
        config.Slot0.kD = 0;
        config.Slot0.kS = 0;
        config.Slot0.kV = Constants.RobotConstants.THEORETICAL_X60_KV / BackIntakeConstants.MOTOR_TO_ROLLER_REDUCTION;
        config.Slot0.kA = 0;

        return config;
    }

    private static TalonFXConfiguration getLeftConfig() {
        TalonFXConfiguration config = getGeneralConfig();

        // this is the leader, we want this motor's positive output to correspond to intaking
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        return config;
    }

    private static TalonFXConfiguration getRightConfig() {
        TalonFXConfiguration config = getGeneralConfig();

        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        return config;
    }

    private static CANrangeConfiguration getCanRangeConfig() {
        CANrangeConfiguration config = new CANrangeConfiguration();

        config.FovParams.FOVCenterX = 0;
        config.FovParams.FOVCenterY = 0;
        config.FovParams.FOVRangeX = 6.75;
        config.FovParams.FOVRangeY = 6.75;

        config.ToFParams.UpdateMode = UpdateModeValue.ShortRange100Hz;
        config.ProximityParams.ProximityThreshold = BackIntakeConstants.NOTE_RANGE_DETECTION_THRESHOLD_METERS;
        config.ProximityParams.ProximityHysteresis = 0.01;

        return config;
    }
}
