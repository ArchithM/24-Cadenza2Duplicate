/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.backintake;

import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team4639.frc2024.Constants;
import org.team4639.frc2024.RobotState;
import org.team4639.frc2024.subsystems.frontintake.FrontIntake;
import org.team4639.lib.util.FullSubsystem;

public class BackIntake extends FullSubsystem {
    private final BackIntakeIO rollersIO;
    private final BackIntakeIOInputsAutoLogged rollerInputs =
            new BackIntakeIOInputsAutoLogged();

    public enum WantedState {
        IDLE,
        INTAKE,
        FRONT_INTAKE,
        OUTTAKE,
        FEED
    }

    public enum SystemState {
        IDLE,
        INTAKE,
        FRONT_INTAKE,
        OUTTAKE,
        FEED,
        HAS_NOTE,
        FRONT_INTAKE_HAS_NOTE,
        FRONT_INTAKE_RE_FEED
    }

    private final RobotState state;

    @Setter
    private WantedState wantedState = WantedState.IDLE;
    private SystemState systemState = SystemState.IDLE;

    public BackIntake(BackIntakeIO rollersIO, RobotState state) {
        this.rollersIO = rollersIO;
        this.state = state;
        rollersIO.updateInputs(rollerInputs);
        setDefaultCommand(run(this::runStateMachine));

        Logger.recordOutput("BackRollers/SystemState", systemState.toString());
    }

    @Override
    public void periodicBeforeScheduler() {
        rollersIO.updateInputs(rollerInputs);
        Logger.processInputs("BackRollers", rollerInputs);
    }

    @Override
    public void periodicAfterScheduler() {
        state.acceptCANMeasurement(rollerInputs.leftConnected);
        state.acceptCANMeasurement(rollerInputs.rightConnected);

        state.acceptTemperatureMeasurement(rollerInputs.leftCelsius);
        state.acceptTemperatureMeasurement(rollerInputs.rightCelsius);

        state.setNoteStowed(noteStowed() || state.isNoteStowed());
        state.setFeeding(rollerInputs.leftMechanismRotationsPerSecond > 0);
    }

    private void runStateMachine() {
        SystemState newState = handleStateTransitions();
        if (newState != systemState) {
            Logger.recordOutput("BackRollers/SystemState", newState.toString());
            systemState = newState;
        }

        switch (systemState) {
            case IDLE, HAS_NOTE -> handleIdle();
            case INTAKE, FRONT_INTAKE_RE_FEED -> handleIntake();
            case OUTTAKE -> handleOuttake();
            case FEED -> handleFeed();
            case FRONT_INTAKE, FRONT_INTAKE_HAS_NOTE -> handleFrontIntake();
        }
    }

    public SystemState handleStateTransitions() {
        return switch (wantedState) {
            case IDLE -> SystemState.IDLE;
            case INTAKE -> {
                if (rollerInputs.noteDetected) {
                    yield SystemState.HAS_NOTE;
                } else {
                    yield SystemState.INTAKE;
                }
            }
            case OUTTAKE -> SystemState.OUTTAKE;
            case FEED -> SystemState.FEED;
            case FRONT_INTAKE -> {
                if (Constants.currentMode == Constants.Mode.SIM) {
                    if (rollerInputs.noteDetected || state.isNoteStowed()) {
                        yield SystemState.HAS_NOTE;
                    }
                }
                if (rollerInputs.noteDetected) {
                    if (systemState == SystemState.FRONT_INTAKE) {
                        yield SystemState.FRONT_INTAKE_HAS_NOTE;
                    } else {
                        yield SystemState.HAS_NOTE;
                    }
                } else {
                    if (systemState == SystemState.FRONT_INTAKE_HAS_NOTE) {
                        yield SystemState.FRONT_INTAKE_RE_FEED;
                    } else {
                        yield SystemState.FRONT_INTAKE;
                    }
                }
            }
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
        rollersIO.setSetpointMechanismRotationsPerSecond(-BackIntakeConstants.BACK_INTAKE_MECHANISM_RPS.get());
    }

    public void handleFeed() {
        System.out.println("handle feed");
        rollersIO.setSetpointMechanismRotationsPerSecond(BackIntakeConstants.BACK_INTAKE_FEEDING_RPS.get());
    }

    public void handleFrontIntake() {
        rollersIO.setSetpointMechanismRotationsPerSecond(-BackIntakeConstants.BACK_INTAKE_FEEDING_RPS.get());
    }

    public boolean noteStowed() {
        return systemState == SystemState.HAS_NOTE;
    }
}
