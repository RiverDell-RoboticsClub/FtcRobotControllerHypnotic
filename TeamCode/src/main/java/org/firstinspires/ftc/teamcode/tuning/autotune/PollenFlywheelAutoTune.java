package org.firstinspires.ftc.teamcode.tuning.autotune;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.shooting.FlywheelController;

/**
 * FtcAutoTune on the pollen flywheel (CLOSE gain set). See {@link FlywheelAutoTuneOpMode} for how the test works.
 *
 * This file only says WHICH wheel to tune. If the motor's config name or
 * direction ever changes in Teleop, change it here too — the tuner
 * must spin the same motor the same way TeleOp does, or the gains are
 * for a wheel that doesn't exist.
 */
@TeleOp(name = "AutoTune Pollen Flywheel", group = "Tuning")
public class PollenFlywheelAutoTune extends FlywheelAutoTuneOpMode {

    @Override
    String label() {
        return "Pollen";
    }

    @Override
    String gainPrefix() {
        return "CLOSE";
    }

    @Override
    String motorName() {
        return "pollenShooter"; // same name Teleop uses
    }

    @Override
    DcMotorSimple.Direction direction() {
        return DcMotorSimple.Direction.FORWARD; // Teleop sets no direction (FORWARD default). NOTE: tests/PIDTest set REVERSE on pollenShooter — if the wheel spins the wrong way, flip this AND Teleop together
    }

    @Override
    double targetRpm() {
        return FlywheelController.closeRPM;
    }
}
