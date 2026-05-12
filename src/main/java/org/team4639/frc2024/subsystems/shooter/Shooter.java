/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team4639.frc2024.RobotState;
import org.team4639.lib.util.FullSubsystem;

import java.util.Arrays;
import java.util.stream.IntStream;

import static edu.wpi.first.units.Units.Volts;
import static org.team4639.frc2024.subsystems.shooter.ShooterConstants.SHOOTING_RPM_TOLERANCE;

public class Shooter extends FullSubsystem {
    private final RobotState state;
    private final ShooterIO io;
    private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

    private final double IDLE_VOLTAGE = 0;

    @Setter
    private double MANUAL_RPM = 0;

    @Getter
    private final ShooterSysID sysID = new ShooterSysID.ShooterSysIDWPI(this, inputs);

    private record ShooterSetpoint(double mechanismRotationsPerMinute, double nextMechanismRotationsPerMinute){
        static ShooterSetpoint IDLE = new ShooterSetpoint(0.0, 0.0);
    }

    public enum WantedState {
        OFF,
        IDLE,
        SCORING,
        FRONT_INTAKE,
        AMP,
        MANUAL
    }

    public enum SystemState {
        OFF,
        IDLE,
        SCORING,
        FRONT_INTAKE,
        AMP,
        MANUAL
    }

    @Setter
    private WantedState wantedState = WantedState.OFF;
    private SystemState systemState = SystemState.OFF;

    public Shooter(ShooterIO io, RobotState state) {
        this.io = io;
        this.state = state;

        this.setDefaultCommand(this.run(this::runStateMachine));
        Logger.recordOutput("Shooter/SystemState", systemState.toString());
    }

    @Override
    public void periodicBeforeScheduler() {
        io.updateInputs(inputs);
        Logger.processInputs("Shooter", inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        IntStream.range(0, inputs.connected.length).mapToObj(i -> inputs.connected[i]).forEach(state::acceptCANMeasurement);
        Arrays.stream(inputs.celsius).forEach(state::acceptTemperatureMeasurement);
        Logger.recordOutput("Shooter/Setpoint", getSetpoint().mechanismRotationsPerMinute);
        state.setCurrentScoringRPM(inputs.mechanismRPM[0]);
    }

    private SystemState handleStateTransitions() {
        return switch (wantedState) {
            case SCORING -> SystemState.SCORING;
            case IDLE -> SystemState.IDLE;
            case MANUAL ->  SystemState.MANUAL;
            case AMP -> SystemState.AMP;
            default -> SystemState.OFF;
        };
    }

    private void handleOff() {
        io.setVoltage(0);
    }

    private void handleScoring() {
        var setpoint = getSetpoint();
        io.setSetpointMechanismRPM(setpoint.mechanismRotationsPerMinute, setpoint.nextMechanismRotationsPerMinute);
    }

    private void handleAmp() {
        var setpoint = getSetpoint();
        io.setSetpointMechanismRPM(setpoint.mechanismRotationsPerMinute, setpoint.nextMechanismRotationsPerMinute);
    }

    private void handleIdle() {
        io.setVoltage(IDLE_VOLTAGE);
    }

    private void handleManual() {
        var setpoint = getSetpoint();
        io.setSetpointMechanismRPM(setpoint.mechanismRotationsPerMinute, setpoint.nextMechanismRotationsPerMinute);
    }

    private void handleFrontIntake() {
        var setpoint = getSetpoint();
        io.setSetpointMechanismRPM(setpoint.mechanismRotationsPerMinute, setpoint.nextMechanismRotationsPerMinute);
    }

    public boolean atSetpoint() {
        return MathUtil.isNear(getSetpoint().mechanismRotationsPerMinute, inputs.mechanismRPM[0], SHOOTING_RPM_TOLERANCE);
    }

    @AutoLogOutput(key="Shooter/Above Setpoint")
    public boolean aboveSetpoint() {

        return inputs.mechanismRPM[0] + SHOOTING_RPM_TOLERANCE > getSetpoint().mechanismRotationsPerMinute;
    }

    /**
     * Should not be called in comp code. All usages of
     * setVoltage() needed for comp should be called internally.
     * @param volts voltage to set shooter motors to
     */
    protected void setVoltage(Voltage volts) {
        io.setVoltage(volts.in(Volts));
    }


    public ShooterSetpoint getSetpoint() {
        return switch(wantedState){
            case OFF, IDLE -> ShooterSetpoint.IDLE;
            case SCORING -> {
                var desiredSetpoint = state.getScoringSetpoint(this);
                var nextSetpoint = state.getNextScoringSetpoint(this);
                var rotationsPerMinute = desiredSetpoint.shooterRotationsPerMinute();
                var nextRotationsPerMinute = nextSetpoint.shooterRotationsPerMinute();

                yield new ShooterSetpoint(rotationsPerMinute, nextRotationsPerMinute);
            }
            case FRONT_INTAKE -> new ShooterSetpoint(ShooterConstants.FRONT_INTAKE_MECHANISM_RPS.get(), ShooterConstants.FRONT_INTAKE_MECHANISM_RPS.get());
            case MANUAL -> new ShooterSetpoint(MANUAL_RPM, MANUAL_RPM);
            case AMP -> new ShooterSetpoint(ShooterConstants.AMP_MECHANISM_RPS.get(),  ShooterConstants.AMP_MECHANISM_RPS.get());
        };
    }


    private void runStateMachine() {
        SystemState newState = handleStateTransitions();
        if (newState != systemState) {
            Logger.recordOutput("Shooter/SystemState", newState.toString());
            systemState = newState;
        }

        if (DriverStation.isDisabled()) {
            systemState = SystemState.OFF;
        }

        switch (systemState) {
            case OFF:
                handleOff();
                break;
            case IDLE:
                handleIdle();
                break;
            case SCORING:
                handleScoring();
                break;
            case MANUAL:
                handleManual();
                break;
            case AMP:
                handleAmp();
                break;
            case FRONT_INTAKE:
                handleFrontIntake();
        }
    }
}
