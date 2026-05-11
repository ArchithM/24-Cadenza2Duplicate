/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.frontintake;

import lombok.Setter;
import org.littletonrobotics.junction.Logger;
import org.team4639.frc2024.RobotState;
import org.team4639.frc2024.subsystems.backintake.BackIntakeConstants;
import org.team4639.lib.util.FullSubsystem;

public class FrontIntake extends FullSubsystem {
    private final FrontIntakeIO rollersIO;
    private final FrontIntakeIOInputsAutoLogged rollerInputs =
            new FrontIntakeIOInputsAutoLogged();

    public enum WantedState {
        IDLE,
        INTAKE,
        OUTTAKE
    }

    public enum SystemState {
        IDLE,
        INTAKE,
        OUTTAKE
    }

    private final RobotState state;

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLE;

    public FrontIntake(FrontIntakeIO rollersIO, RobotState state) {
        this.rollersIO = rollersIO;
        this.state = state;
        rollersIO.updateInputs(rollerInputs);
        setDefaultCommand(run(this::runStateMachine));

        Logger.recordOutput("FrontRollers/SystemState", systemState.toString());
    }

    @Override
    public void periodicBeforeScheduler() {
        rollersIO.updateInputs(rollerInputs);
        Logger.processInputs("FrontRollers", rollerInputs);
    }

    @Override
    public void periodicAfterScheduler() {
        state.acceptCANMeasurement(rollerInputs.connected);

        state.acceptTemperatureMeasurement(rollerInputs.celsius);
    }

    private void runStateMachine() {
        SystemState newState = handleStateTransitions();
        if (newState != systemState) {
            Logger.recordOutput("FrontRollers/SystemState", newState.toString());
            systemState = newState;
        }

        switch (systemState) {
            case IDLE -> handleIdle();
            case INTAKE -> handleIntake();
            case OUTTAKE -> handleOuttake();
        }
    }

    public SystemState handleStateTransitions() {
        return switch (wantedState) {
            case IDLE -> SystemState.IDLE;
            case INTAKE -> SystemState.INTAKE;
            case OUTTAKE -> SystemState.OUTTAKE;
        };
    }

    public void handleIdle() {
        rollersIO.setVoltage(0);
    }

    public void handleIntake() {
        System.out.println("handle intake");
        rollersIO.setSetpointMechanismRotationsPerSecond(BackIntakeConstants.BACK_INTAKE_MECHANISM_RPS.get());
    }

    public void handleOuttake() {
        rollersIO.setSetpointMechanismRotationsPerSecond(-BackIntakeConstants.BACK_INTAKE_FEEDING_RPS.get());
    }
}
