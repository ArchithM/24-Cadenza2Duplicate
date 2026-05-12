/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.subsystems.frontintake;

import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;
import org.team4639.frc2024.RobotState;
import org.team4639.frc2024.subsystems.backintake.BackIntakeConstants;

import static edu.wpi.first.units.Units.Inches;

public class FrontIntakeIOSim implements FrontIntakeIO {
    private double mechanismRotationsPerSecond;
    private final IntakeSimulation intakeSimulation;

    public FrontIntakeIOSim(AbstractDriveTrainSimulation driveTrainSimulation) {
        this.intakeSimulation = IntakeSimulation.InTheFrameIntake(
                "Note",
                driveTrainSimulation,
                Inches.of(29.5),
                IntakeSimulation.IntakeSide.FRONT,
                1
        );
    }

    @Override
    public void setSetpointMechanismRotationsPerSecond(double mechanismRotationsPerSecond) {
        this.mechanismRotationsPerSecond = mechanismRotationsPerSecond;
        boolean intakeRunning = mechanismRotationsPerSecond == BackIntakeConstants.BACK_INTAKE_MECHANISM_RPS.get();
        boolean intakeFeeding = mechanismRotationsPerSecond == BackIntakeConstants.BACK_INTAKE_FEEDING_RPS.get();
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
    public void updateInputs(FrontIntakeIOInputs inputs) {
        inputs.mechanismRotationsPerSecond = mechanismRotationsPerSecond;
        if (RobotState.getInstance().getCurrentScoringRPM() >= 10 && RobotState.getInstance().isFeeding()) {
            intakeSimulation.obtainGamePieceFromIntake();
            RobotState.getInstance().setNoteStowed(false);
        }
        RobotState.getInstance().setNoteStowed(intakeSimulation.getGamePiecesAmount() != 0 || RobotState.getInstance().isNoteStowed());
    }

    @Override
    public void setVoltage(double volts) {
        if (volts == 0) this.mechanismRotationsPerSecond = 0;
    }
}
