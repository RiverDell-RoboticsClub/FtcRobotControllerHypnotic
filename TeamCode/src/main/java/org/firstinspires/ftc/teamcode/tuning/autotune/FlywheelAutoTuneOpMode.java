package org.firstinspires.ftc.teamcode.tuning.autotune;

import com.aaravdhawan25.pidautotuner.ftc.PIDMaster;
import com.aaravdhawan25.pidautotuner.ftc.dashboard.AutoTuneTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.shooting.FlywheelController;
import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * FtcAutoTune's velocity PIDF tuner (https://ftcautotune.dev/) on one Hypnotic flywheel, with the
 * result converted into FlywheelController units, ready to paste over the CLOSE_/FAR_ gain fields
 * (or type into Panels live). Same setup BioHORS (33950) runs on its shooters.
 *
 * ROBOT ON BLOCKS OR IN A CLEAR AREA, NO BALLS LOADED. The relay test drives the flywheel
 * bang-bang, full forward and full reverse, around the target.
 *
 *   1. Relay test (~10-30 s): the wheel oscillates around the target RPM; Ku and Tu are measured.
 *   2. Feedforward sweep (~5 s): open loop at each FEEDFORWARD_TEST_POWERS level; kF is fitted.
 *      The battery voltage is averaged over this phase, so the feedforward can be scaled to 12 V.
 *   3. Six Ziegler-Nichols candidates in FtcAutoTune units, then the "classic ZN" one (the library's
 *      velocity default) converted for FlywheelController. Hold gamepad1.A to live-test it with
 *      FtcAutoTune's own controller (no voltage scaling, no RPM filter), not FlywheelController.
 *
 * FlywheelController filters RPM and smooths power; the relay test sees neither, so the pasted
 * gains can ring a little more than the live test showed. Check the hold in TeleOp before
 * trusting them in a match.
 *
 * Settings: tuning/autotune/TuningConfig. Motor name matches Teleop; target RPM and
 * ticks/rev come from FlywheelController's Panels fields through the subclass.
 */
abstract class FlywheelAutoTuneOpMode extends LinearOpMode {

    /** Index of "PD (classic ZN)" in FtcAutoTune's candidate list, its velocity default. */
    static final int CLASSIC_ZN = 4;

    abstract String label();

    /** Gain-field prefix in FlywheelController: "CLOSE" (pollen) or "FAR" (nectar). */
    abstract String gainPrefix();

    abstract String motorName();

    abstract DcMotorSimple.Direction direction();

    abstract double targetRpm();

    private VoltageSensor battery;

    @Override
    public void runOpMode() {
        telemetry = new AutoTuneTelemetry(hardwareMap, telemetry);
        try {
            battery = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception ignored) {
        }

        double ticksPerRev = FlywheelController.TICKS_PER_REV;
        double targetTicksPerSec = AutoTuneGains.rpmToTicksPerSec(targetRpm(), ticksPerRev);

        telemetry.addLine("=== FtcAutoTune: " + label() + " flywheel ===");
        telemetry.addLine("Robot on blocks, NO BALLS loaded.");
        telemetry.addData("Motor", "%s (%s)", motorName(), direction());
        telemetry.addData("Target", "%.0f RPM (%.1f ticks/s), from FlywheelController",
                targetRpm(), targetTicksPerSec);
        telemetry.addLine("TuningConfig is read at START: edit it on Pulse now.");
        telemetry.addLine("Edits after START need a restart of this OpMode.");
        telemetry.addLine("Press START. The relay test runs automatically.");
        telemetry.update();

        // INIT phase: nothing spins yet. This is when you may edit TuningConfig
        // values on the Pulse dashboard; they are read once, right after START.
        waitForStart();
        if (isStopRequested()) return;

        // Built after START so TuningConfig edits made during INIT are the ones the test runs with.
        PIDMaster pid = new PIDMaster(
                hardwareMap, motorName(), direction() == DcMotorSimple.Direction.REVERSE, false,
                targetTicksPerSec,
                AutoTuneGains.rpmToTicksPerSec(TuningConfig.VELOCITY_HYSTERESIS_RPM, ticksPerRev),
                TuningConfig.RELAY_AMPLITUDE, TuningConfig.CYCLES_TO_COLLECT, TuningConfig.CYCLES_TO_IGNORE,
                TuningConfig.RELAY_TEST_TIMEOUT_S, TuningConfig.FEEDFORWARD_TEST_POWERS,
                TuningConfig.FEEDFORWARD_SETTLE_TIME_S, TuningConfig.TUNE_INTEGRAL_TERM,
                ticksPerRev);
        // PIDMaster's relay timeout is checked against getRuntime(), which counts from INIT.
        resetRuntime();

        // Run the test: relay oscillation first, then the feedforward sweep.
        // While the sweep runs, average the battery voltage — the printed
        // feedforward numbers are scaled from that voltage to 12 V, which is
        // what lets FlywheelController compensate as the battery drains.
        double voltSum = 0;
        int voltCount = 0;
        while (opModeIsActive() && !pid.isTuningComplete()) {
            pid.tuningStep(getRuntime());
            if ("FEEDFORWARD_SWEEP".equals(pid.getSnapshot().optString("phase"))) {
                double v = volts();
                if (v > 0) {
                    voltSum += v;
                    voltCount++;
                }
            }
            for (String line : pid.getTelemetryLines()) telemetry.addLine(line);
            telemetry.update();
        }

        // Test finished. Convert the winning candidate into FlywheelController
        // units and print paste-ready lines (telemetry + robot log).
        List<String> paste = new ArrayList<>();
        if (pid.isTuningSuccessful()) {
            paste = pasteLines(pid.getSnapshot(), ticksPerRev,
                    voltCount > 0 ? voltSum / voltCount : Double.NaN);
            for (String l : paste) RobotLog.ii("FlywheelAutoTune", l);
        }

        while (opModeIsActive()) {
            if (!pid.isTuningSuccessful()) {
                for (String line : pid.getTelemetryLines()) telemetry.addLine(line);
            } else {
                for (String line : pid.getResultTelemetryLines()) telemetry.addLine(line);
                telemetry.addLine();
                telemetry.addLine("=== Paste into FlywheelController (also in the robot log, tag FlywheelAutoTune) ===");
                for (String l : paste) telemetry.addLine(l);
                // Hold A to live-test the tuned gains with the library's own
                // controller before pasting. Release = motor stops.
                if (gamepad1.a) {
                    telemetry.addLine();
                    for (String line : pid.liveTestStep(getRuntime())) telemetry.addLine(line);
                } else {
                    pid.stopLiveTest();
                }
            }
            telemetry.update();
        }
        pid.stop();
    }

    /**
     * Builds the lines to paste over the CLOSE_/FAR_ fields in
     * FlywheelController (or type into Panels). ffReferenceVoltage is always
     * 12.0 from AutoTune — paste it too, it pairs with the max-ticks number.
     */
    private List<String> pasteLines(JSONObject snap, double ticksPerRev, double vSweep) {
        List<String> out = new ArrayList<>();
        JSONArray candidates = snap.optJSONArray("candidates");
        double kF = snap.optDouble("kF", Double.NaN);
        if (candidates == null || candidates.length() <= CLASSIC_ZN || !(kF > 0) || !(vSweep > 0)) {
            out.add("// " + label() + ": no usable kF or battery reading from the sweep; nothing to paste.");
            return out;
        }
        JSONObject c = candidates.optJSONObject(CLASSIC_ZN);
        AutoTuneGains.Converted g = AutoTuneGains.convert(c.optDouble("kP"), c.optDouble("kI"),
                c.optDouble("kD"), kF, ticksPerRev, vSweep);
        String p = gainPrefix();
        out.add(String.format(Locale.ROOT,
                "// %s: CALIBRATED FROM ROBOT by FtcAutoTune v1.4.3, %s candidate, Ku %.6f Tu %.4f s, "
                        + "kF sweep at %.2f V",
                label(), c.optString("label"), snap.optDouble("ku"), snap.optDouble("tu"), vSweep));
        out.add(String.format(Locale.ROOT, "%s_ffReferenceVoltage = %.1f;", p, AutoTuneGains.V_REF));
        out.add(String.format(Locale.ROOT, "%s_ffReferenceMaxTicksPerSec = %.1f;", p, g.ffReferenceMaxTicksPerSec));
        out.add(String.format(Locale.ROOT, "%s_kF = 1.0;", p));
        out.add(String.format(Locale.ROOT, "%s_kP = %.6f;", p, g.kP));
        out.add(String.format(Locale.ROOT, "%s_kI = %.6f;", p, g.kI));
        out.add(String.format(Locale.ROOT, "%s_kD = %.6f;", p, g.kD));
        return out;
    }

    private double volts() {
        try {
            if (battery != null) return battery.getVoltage();
        } catch (Exception ignored) {
        }
        return 0;
    }
}
