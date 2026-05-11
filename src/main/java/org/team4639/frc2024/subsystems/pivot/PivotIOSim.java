/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.pivot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import org.team4639.frc2024.Robot;

public class PivotIOSim implements PivotIO {
    private final SingleJointedArmSim hoodSim = new SingleJointedArmSim(
            DCMotor.getKrakenX44(1),
            PivotConstants.MOTOR_TO_PIVOT_REDUCTION,
            0.0000000001,
            Units.inchesToMeters(7.156),
            Units.degreesToRadians(PivotConstants.MIN_LAUNCH_DEGREES),
            Units.degreesToRadians(PivotConstants.MAX_LAUNCH_DEGREES),
            false,
            Units.rotationsToRadians(PivotConstants.MIN_LAUNCH_DEGREES),
            0.00001,
            0.0001
    );
    private final ProfiledPIDController hoodPIDController = new ProfiledPIDController(
            0, 0, 0,
            new TrapezoidProfile.Constraints(
                    10, 10
            )
    );
    private double appliedVolts = 0.0;
    private double pivotSetpointRotations = 0.0;

    @Override
    public void updateInputs(PivotIOInputs inputs) {
        setSetpointMechanismRotations(pivotSetpointRotations);
        hoodSim.update(Robot.defaultPeriodSecs);

        inputs.volts = appliedVolts;
        inputs.mechanismRotations = Units.radiansToRotations(hoodSim.getAngleRads());
        inputs.mechanismRotationsPerSecond = Units.radiansToRotations(hoodSim.getVelocityRadPerSec());
    }

    @Override
    public void setSetpointMechanismRotations(double mechanismRotations, double mechanismRotationsPerSecond) {
        pivotSetpointRotations = mechanismRotations;
        pivotSetpointRotations = MathUtil.clamp(pivotSetpointRotations, Units.degreesToRotations(PivotConstants.MIN_LAUNCH_DEGREES), Units.degreesToRotations(PivotConstants.MAX_LAUNCH_DEGREES));
        hoodPIDController.setGoal(pivotSetpointRotations);
        appliedVolts = hoodPIDController.calculate(Units.radiansToRotations(hoodSim.getAngleRads()));
        appliedVolts = MathUtil.clamp(appliedVolts, -12, 12);
        hoodSim.setInputVoltage(appliedVolts);
    }

    @Override
    public void setSetpointMechanismRotations(double mechanismRotations) {
        setSetpointMechanismRotations(mechanismRotations, 0);
    }

    @Override
    public void setPositionMechanismRotations(double mechanismRotations){
        hoodSim.setState(Units.rotationsToRadians(mechanismRotations), 0);
    }
}
