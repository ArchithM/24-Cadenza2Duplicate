/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.pivot;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import org.team4639.frc2024.Constants;

public class PivotConfigs {
    public static final TalonFXConfiguration pivotConfig = createPivotConfig();

    private static TalonFXConfiguration createPivotConfig() {
        TalonFXConfiguration pivotConfig = new TalonFXConfiguration();

        pivotConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        pivotConfig.Feedback.SensorToMechanismRatio = 1.0 / PivotConstants.MOTOR_TO_PIVOT_REDUCTION;

        pivotConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        pivotConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        pivotConfig.CurrentLimits.StatorCurrentLimit = 20;
        pivotConfig.CurrentLimits.SupplyCurrentLimit = 20;

        pivotConfig.Audio.BeepOnConfig = false;

        // positive moves the pivot up
        pivotConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        pivotConfig.Slot0.kP = 10;
        pivotConfig.Slot0.kI = 0;
        pivotConfig.Slot0.kD = 4;
        pivotConfig.Slot0.kS = 0;
        pivotConfig.Slot0.kV = Constants.RobotConstants.THEORETICAL_X44_KV / PivotConstants.MOTOR_TO_PIVOT_REDUCTION;
        pivotConfig.Slot0.kA = 0;

        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast; // only for disabled, a trigger sets it on enable

        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = Units.degreesToRotations(PivotConstants.MAX_LAUNCH_DEGREES);
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = Units.degreesToRotations(PivotConstants.MIN_LAUNCH_DEGREES);

        return pivotConfig;
    }
}
