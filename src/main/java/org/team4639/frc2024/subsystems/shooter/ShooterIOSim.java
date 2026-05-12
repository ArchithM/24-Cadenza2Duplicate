/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import org.team4639.frc2024.Robot;

public class ShooterIOSim implements ShooterIO {

    private final FlywheelSim flywheelSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(DCMotor.getKrakenX60(2), 0.0001, 1),
            DCMotor.getKrakenX60(2),
            0.025);

    private final PIDController flywheelFeedback = new PIDController(0.0, 0, 0);
    private final SimpleMotorFeedforward flywheelFeedforward = new SimpleMotorFeedforward(0, 0.00199);

    private double topAppliedVolts = 0.0;
    private double bottomAppliedVolts = 0.0;

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
//        setSetpointMechanismRPM(flywheelFeedback.getSetpoint());
        flywheelSim.update(Robot.defaultPeriodSecs);

        inputs.volts = new double[] {topAppliedVolts, bottomAppliedVolts};
        inputs.mechanismRPM = new double[] {flywheelSim.getAngularVelocityRPM(), flywheelSim.getAngularVelocityRPM()};
    }

    @Override
    public void setVoltage(double appliedVolts) {
        this.topAppliedVolts = appliedVolts;
        this.bottomAppliedVolts = -appliedVolts;
        flywheelSim.setInputVoltage(appliedVolts);
    }

    @Override
    public void setSetpointMechanismRPM(double mechanismRPM, double nextMechanismRPM) {
        flywheelFeedback.setSetpoint(mechanismRPM);
        topAppliedVolts = flywheelFeedback.calculate(flywheelSim.getAngularVelocityRPM()) + flywheelFeedforward.calculateWithVelocities(mechanismRPM, nextMechanismRPM);
        topAppliedVolts = MathUtil.clamp(topAppliedVolts, -12, 12);
        bottomAppliedVolts = -topAppliedVolts;
        flywheelSim.setInputVoltage(topAppliedVolts);
    }

    @Override
    public void setSetpointMechanismRPM(double mechanismRPM) {
        setSetpointMechanismRPM(mechanismRPM, mechanismRPM);
    }
}
