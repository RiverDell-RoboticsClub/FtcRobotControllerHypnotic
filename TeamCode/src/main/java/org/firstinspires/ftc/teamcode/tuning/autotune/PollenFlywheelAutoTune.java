package org.firstinspires.ftc.teamcode.tuning.autotune;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * FtcAutoTune on the pollen flywheel.
 * See FlywheelAutoTuneOpMode for how the test works and how to run it.
 *
 * This file only says WHICH wheel to tune. The motor name and direction
 * must match TeleOp exactly: TeleOp gets "pollenShooter" from the hardware map
 * and sets no direction (FORWARD default). If either changes in TeleOp,
 * change it here too.
 *
 * ROBOT ON BLOCKS, NO BALLS LOADED before you press START.
 */
@TeleOp(name = "AutoTune Pollen Flywheel", group = "Tuning")
public class PollenFlywheelAutoTune extends FlywheelAutoTuneOpMode {

    @Override
    String label() {
        return "Pollen";
    }

    @Override
    String motorName() {
        return "pollenShooter"; // same config name TeleOp uses
    }

    @Override
    DcMotorSimple.Direction direction() {
        return DcMotorSimple.Direction.FORWARD; // TeleOp sets no shooter direction
    }

    @Override
    String pidVariable() {
        return "pollenPID"; // variable name in Teleop.init(), for the paste line
    }

    @Override
    String motorVariable() {
        return "pollenShooter"; // variable name in Teleop.init(), for the paste line
    }
}
