/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.backintake;

import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;
import org.team4639.frc2024.RobotState;

import static edu.wpi.first.units.Units.Inches;

public class BackIntakeIOSim implements BackIntakeIO {
    private double mechanismRotationsPerSecond;
    private final IntakeSimulation intakeSimulation;

    public BackIntakeIOSim(AbstractDriveTrainSimulation driveTrainSimulation) {
        this.intakeSimulation = IntakeSimulation.InTheFrameIntake(
                "Note",
                driveTrainSimulation,
                Inches.of(29.5),
                IntakeSimulation.IntakeSide.BACK,
                1
        );
    }

    @Override
    public void setSetpointMechanismRotationsPerSecond(double mechanismRotationsPerSecond) {
        this.mechanismRotationsPerSecond = mechanismRotationsPerSecond;
        boolean intakeRunning = mechanismRotationsPerSecond == BackIntakeConstants.BACK_INTAKE_MECHANISM_RPS.get();
        boolean intakeFeeding = Math.abs(mechanismRotationsPerSecond) == BackIntakeConstants.BACK_INTAKE_FEEDING_RPS.get();
        if (intakeRunning) {
            intakeSimulation.startIntake();
        } else {
            intakeSimulation.stopIntake();
        }
        if (intakeFeeding) {
            intakeSimulation.obtainGamePieceFromIntake();
        }
    }

    @Override
    public void updateInputs(BackIntakeIOInputs inputs) {
        inputs.leftMechanismRotationsPerSecond = mechanismRotationsPerSecond;
        inputs.rightMechanismRotationsPerSecond = mechanismRotationsPerSecond;
        if (RobotState.getInstance().getCurrentScoringRPM() >= 10 && RobotState.getInstance().isFeeding()) {
            intakeSimulation.obtainGamePieceFromIntake();
            RobotState.getInstance().setNoteStowed(false);
        }
        inputs.noteDetected = intakeSimulation.getGamePiecesAmount() != 0;
    }

    @Override
    public void setVoltage(double volts) {
        if (volts == 0) this.mechanismRotationsPerSecond = 0;
    }
}
