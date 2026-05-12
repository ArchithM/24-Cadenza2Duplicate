/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.pivot;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import org.team4639.frc2024.Robot;
import org.team4639.frc2024.util.CanDeviceId;
import org.team4639.lib.util.Phoenix6Factory;
import org.team4639.lib.util.PhoenixUtil;

public class PivotIOSim implements PivotIO {
    private final SingleJointedArmSim pivotSim = new SingleJointedArmSim(
            DCMotor.getKrakenX60(2),
            5,
            0.02,
            Units.inchesToMeters(23.388),
            Units.degreesToRadians(PivotConstants.MIN_LAUNCH_DEGREES),
            Units.degreesToRadians(PivotConstants.MAX_LAUNCH_DEGREES),
            false,
            Units.degreesToRadians((PivotConstants.MIN_LAUNCH_DEGREES + PivotConstants.MAX_LAUNCH_DEGREES) / 2),
            0.00001,
            0.0001
    );
    private final ProfiledPIDController pivotPIDController = new ProfiledPIDController(
            10, 0, 0,
            new TrapezoidProfile.Constraints(
                    10, 10
            )
    );
    private double appliedVolts = 0.0;
    private double pivotSetpointRotations = 0.0;

    @Override
    public void updateInputs(PivotIOInputs inputs) {
//        setSetpointMechanismRotations(pivotSetpointRotations);
        pivotSim.update(Robot.defaultPeriodSecs);

        inputs.leftVolts = appliedVolts;
        inputs.leftMechanismRotations = Units.radiansToRotations(pivotSim.getAngleRads());
        inputs.leftMechanismRotationsPerSecond = Units.radiansToRotations(pivotSim.getVelocityRadPerSec());

        inputs.rightVolts = -appliedVolts;
        inputs.rightMechanismRotations = -inputs.leftMechanismRotations;
        inputs.rightMechanismRotationsPerSecond = -inputs.leftMechanismRotationsPerSecond;
    }

    @Override
    public void setSetpointMechanismRotations(double mechanismRotations, double mechanismRotationsPerSecond) {
        pivotSetpointRotations = mechanismRotations;
        pivotSetpointRotations = MathUtil.clamp(pivotSetpointRotations, Units.degreesToRotations(PivotConstants.MIN_LAUNCH_DEGREES), Units.degreesToRotations(PivotConstants.MAX_LAUNCH_DEGREES));
        pivotPIDController.setGoal(pivotSetpointRotations);
        appliedVolts = pivotPIDController.calculate(Units.radiansToRotations(pivotSim.getAngleRads()));
        appliedVolts = MathUtil.clamp(appliedVolts, -12, 12);
        pivotSim.setInputVoltage(appliedVolts);
    }

    @Override
    public void setVoltage(double volts) {
        this.appliedVolts = volts;
        pivotSim.setInputVoltage(volts);
    }

    @Override
    public void setSetpointMechanismRotations(double mechanismRotations) {
        setSetpointMechanismRotations(mechanismRotations, 0);
    }

    @Override
    public void setPositionMechanismRotations(double mechanismRotations){
        pivotSim.setState(Units.rotationsToRadians(mechanismRotations), 0);
    }
}
