/* Copyright (c) 2025-2026 FRC 4639. */

package org.team4639.frc2024.constants.ports;

import com.ctre.phoenix6.CANBus;
import org.team4639.frc2024.util.CanDeviceId;
import org.team4639.frc2024.util.PortConfiguration;

public class Cadenza2 {
    public static final PortConfiguration portConfiguration = new PortConfiguration();

    static {
        var maincanivore = new CANBus("MainCANivore");
        var rio = new CANBus("rio");
        portConfiguration.leftBackIntake = new CanDeviceId(20, rio);
        portConfiguration.rightBackIntake = new CanDeviceId(21, rio);
        portConfiguration.frontIntake = new CanDeviceId(22, maincanivore);
        portConfiguration.leftPivot = new CanDeviceId(23, maincanivore);
        portConfiguration.rightPivot = new CanDeviceId(24, maincanivore);
        portConfiguration.topShooter = new CanDeviceId(25, maincanivore);
        portConfiguration.bottomShooter = new CanDeviceId(26, maincanivore);
        portConfiguration.canRange = new CanDeviceId(27, maincanivore);
    }
}
