/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.pivot;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.team4639.frc2024.RobotState;
import org.team4639.frc2024.util.PortConfiguration;
import org.team4639.lib.util.Commands2;
import org.team4639.lib.util.Phoenix6Factory;
import org.team4639.lib.util.PhoenixUtil;

public class PivotIOTalonFX implements PivotIO {
    private final TalonFX leftLeader;
    private final TalonFX rightFollower;

    private final PositionVoltage positionVoltage = new PositionVoltage(0);
    private final VoltageOut voltageOut = new VoltageOut(0);

    private final StatusSignal<Angle> leftPosition;
    private final StatusSignal<AngularVelocity> leftVelocity;
    private final StatusSignal<Voltage> leftVoltage;
    private final StatusSignal<Current> leftCurrent;

    private final StatusSignal<Angle> rightPosition;
    private final StatusSignal<AngularVelocity> rightVelocity;
    private final StatusSignal<Voltage> rightVoltage;
    private final StatusSignal<Current> rightCurrent;

    public PivotIOTalonFX(PortConfiguration ports) {
        leftLeader = Phoenix6Factory.createDefaultTalon(ports.leftPivot, true);
        rightFollower = Phoenix6Factory.createDefaultTalon(ports.rightPivot, true);

        PhoenixUtil.tryUntilOk(5, () -> leftLeader.getConfigurator().apply(PivotConfigs.pivotConfig));
        rightFollower.setControl(new Follower(leftLeader.getDeviceID(), MotorAlignmentValue.Opposed));

        leftPosition = leftLeader.getPosition();
        leftVelocity = leftLeader.getVelocity();
        leftVoltage = leftLeader.getMotorVoltage();
        leftCurrent = leftLeader.getStatorCurrent();

        rightPosition = rightFollower.getPosition();
        rightVelocity = rightFollower.getVelocity();
        rightVoltage = rightFollower.getMotorVoltage();
        rightCurrent = rightFollower.getStatorCurrent();

        RobotState.disabled.onTrue(Commands2.action(() -> PhoenixUtil.tryUntilOk(5, () -> leftLeader.setNeutralMode(NeutralModeValue.Coast))));
        RobotState.disabled.onFalse(Commands2.action(() -> PhoenixUtil.tryUntilOk(5, () -> leftLeader.setNeutralMode(NeutralModeValue.Brake))));

        voltageOut.IgnoreSoftwareLimits = true;
        positionVoltage.IgnoreSoftwareLimits = false;
    }

    @Override
    public void setSetpointMechanismRotations(double mechanismRotations) {
        setSetpointMechanismRotations(mechanismRotations, 0);
    }

    @Override
    public void setSetpointMechanismRotations(double mechanismRotations, double mechanismRotationsPerSecond) {
        System.out.println("Pivot Setpoint " + mechanismRotations);
        positionVoltage.Position = mechanismRotations;
        positionVoltage.Velocity = mechanismRotationsPerSecond;
        leftLeader.setControl(positionVoltage);
    }

    @Override
    public void updateInputs(PivotIOInputs inputs) {
        inputs.leftConnected =
                BaseStatusSignal.refreshAll(
                                leftVoltage,
                                leftCurrent,
                                leftLeader.getDeviceTemp(),
                                leftVelocity,
                                leftPosition)
                        .isOK();
        inputs.leftVolts = leftVoltage.getValueAsDouble();
        inputs.leftAmps = leftCurrent.getValueAsDouble();
        inputs.leftCelsius = leftLeader.getDeviceTemp().getValueAsDouble();
        inputs.leftMechanismRotations = leftPosition.getValueAsDouble();
        inputs.leftMechanismRotationsPerSecond = leftVelocity.getValueAsDouble();

        inputs.rightConnected =
                BaseStatusSignal.refreshAll(
                                rightVoltage,
                                rightCurrent,
                                rightFollower.getDeviceTemp(),
                                rightVelocity,
                                rightPosition)
                        .isOK();
        inputs.rightVolts = rightVoltage.getValueAsDouble();
        inputs.rightAmps = rightCurrent.getValueAsDouble();
        inputs.rightCelsius = rightFollower.getDeviceTemp().getValueAsDouble();
        inputs.rightMechanismRotations = rightPosition.getValueAsDouble();
        inputs.rightMechanismRotationsPerSecond = rightVelocity.getValueAsDouble();
    }

    @Override
    public void setVoltage(double volts) {
        System.out.println("Pivot Volts " + volts);
        voltageOut.Output = volts;
        leftLeader.setControl(voltageOut);
    }

    @Override
    public void setPositionMechanismRotations(double mechanismRotations) {
        leftLeader.setPosition(mechanismRotations);
    }
}
