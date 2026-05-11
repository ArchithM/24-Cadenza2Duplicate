/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.frontintake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.units.measure.*;
import org.team4639.frc2024.util.PortConfiguration;
import org.team4639.lib.util.Phoenix6Factory;
import org.team4639.lib.util.PhoenixUtil;

public class FrontIntakeIOTalonFX implements FrontIntakeIO {
    private final TalonFX intakeMotor;

    private final TalonFXConfiguration config = new TalonFXConfiguration();

    private final VelocityVoltage velocityVoltage;
    private final VoltageOut voltageOut;

    private final StatusSignal<Angle> mechanismRotations;
    private final StatusSignal<AngularVelocity> mechanismRotationsPerSecond;
    private final StatusSignal<Voltage> volts;
    private final StatusSignal<Temperature> celsius;
    private final StatusSignal<Current> amps;

    public FrontIntakeIOTalonFX(PortConfiguration portConfiguration) {
        this.intakeMotor = Phoenix6Factory.createDefaultTalon(portConfiguration.frontIntake, true);

        PhoenixUtil.tryUntilOk(5, () -> intakeMotor.getConfigurator().apply(FrontIntakeConfigs.leftConfig));

        velocityVoltage = new VelocityVoltage(0);
        voltageOut = new VoltageOut(0);

        mechanismRotations = intakeMotor.getPosition();
        mechanismRotationsPerSecond = intakeMotor.getVelocity();
        volts = intakeMotor.getMotorVoltage();
        amps = intakeMotor.getTorqueCurrent();
        celsius = intakeMotor.getDeviceTemp();
    }

    @Override
    public void setVoltage(double volts) {
        intakeMotor.setControl(voltageOut.withOutput(volts));
    }

    @Override
    public void setSetpointMechanismRotationsPerSecond(double mechanismRotationsPerSecond) {
        System.out.println("Set Setpoint " + mechanismRotationsPerSecond);
        intakeMotor.setControl(velocityVoltage.withVelocity(mechanismRotationsPerSecond));
    }

    @Override
    public void updateInputs(FrontIntakeIOInputs inputs) {
        inputs.connected =
                BaseStatusSignal.refreshAll(
                                mechanismRotations,
                                mechanismRotationsPerSecond,
                                amps,
                                celsius,
                                volts)
                        .isOK();

        inputs.volts = volts.getValueAsDouble();
        inputs.amps = amps.getValueAsDouble();
        inputs.celsius = celsius.getValueAsDouble();
        inputs.mechanismRotationsPerSecond = mechanismRotationsPerSecond.getValueAsDouble();
        inputs.mechanismRotations = mechanismRotations.getValueAsDouble();
    }
}
