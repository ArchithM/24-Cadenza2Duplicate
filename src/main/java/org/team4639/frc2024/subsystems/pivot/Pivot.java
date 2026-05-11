/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.pivot;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;
import org.team4639.frc2024.RobotState;
import org.team4639.lib.util.FullSubsystem;

import static edu.wpi.first.units.Units.Volts;

public class Pivot extends FullSubsystem {
    private final RobotState state;
    private final PivotIO io;
    private final PivotIOInputsAutoLogged inputs = new PivotIOInputsAutoLogged();

    private final Debouncer homedDebouncer = new Debouncer(0.15, Debouncer.DebounceType.kRising);

    public enum WantedState {
        IDLE,
        SCORING
    }

    public enum SystemState {
        HOME,
        IDLE,
        SCORING
    }

    private record PivotSetpoint(double mechanismRotations, double mechanismRotationsPerSecond){
        static final PivotSetpoint IDLE = new PivotSetpoint(Units.degreesToRotations(PivotConstants.MIN_LAUNCH_DEGREES), 0.0);
    }

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.HOME;

    public Pivot(PivotIO io, RobotState state) {
        this.io = io;
        this.state = state;

        this.setDefaultCommand(this.run(this::runStateMachine));

        Logger.recordOutput("Hood/SystemState", systemState.toString());
    }

    @Override
    public void periodicBeforeScheduler() {
        io.updateInputs(inputs);
        Logger.processInputs("Hood", inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        state.setPivotMechanismRotations(inputs.mechanismRotations);
    }

    private SystemState handleStateTransitions() {
        return switch (wantedState) {
            case SCORING -> SystemState.SCORING;
            case IDLE -> {
                if (systemState == SystemState.HOME) {
                    if (homedDebouncer.calculate(Math.abs(inputs.amps) > PivotConstants.HOME_CURRENT_THRESHOLD)) {
                        io.setPositionMechanismRotations(Units.degreesToRotations(PivotConstants.MIN_LAUNCH_DEGREES));
                        yield SystemState.IDLE;
                    }
                    else yield SystemState.HOME;
                } else yield SystemState.IDLE;
            }
        };
    }

    public PivotSetpoint getSetpoint() {
        return switch (wantedState) {
            case IDLE -> PivotSetpoint.IDLE;
            case SCORING -> {
                double setpointRotations = state.getScoringSetpoint(this).pivotRotations();
                double nextSetpointRotations = state.getNextScoringSetpoint(this).pivotRotations();

                double rotationsPerSecond = nextSetpointRotations - setpointRotations;
                rotationsPerSecond /= 0.02;

                yield new PivotSetpoint(setpointRotations, rotationsPerSecond);
            }
        };
    }

    public void handleSetpointState(){
        PivotSetpoint setpoint = getSetpoint();
        io.setSetpointMechanismRotations(setpoint.mechanismRotations, setpoint.mechanismRotationsPerSecond);
    }

    public void handleHome() {
        io.setVoltage(PivotConstants.HOME_VOLTAGE);
    }

    /**
     * Should not be called in comp code. All usages of setVoltage() needed for comp should be called
     * internally.
     *
     * @param volts
     */
    public void setVoltage(Voltage volts) {
        io.setVoltage(volts.in(Volts));
    }


    private void runStateMachine() {
        SystemState newState = handleStateTransitions();
        if (newState != systemState) {
            Logger.recordOutput("Hood/SystemState", newState.toString());
            systemState = newState;
        }

        if (DriverStation.isDisabled()) {
            systemState = SystemState.IDLE;
        }

        switch (systemState) {
            case IDLE, SCORING -> handleSetpointState();
            case HOME -> handleHome();
        }
    }

}
