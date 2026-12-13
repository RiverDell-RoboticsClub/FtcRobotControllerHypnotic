package org.firstinspires.ftc.teamcode.tuning.autotune;

import com.aaravdhawan25.pidautotuner.ftc.PIDMaster;
import com.aaravdhawan25.pidautotuner.ftc.dashboard.AutoTuneTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * FtcAutoTune's velocity PIDF tuner (https://ftcautotune.dev/) on one
 * Hypnotic flywheel. This is the shared test; PollenFlywheelAutoTune and
 * NectarFlywheelAutoTune just say which wheel to spin.
 *
 * HOW TO RUN IT
 *   ROBOT ON BLOCKS OR IN A CLEAR AREA, NO BALLS LOADED. The relay test
 *   drives the flywheel bang-bang, full forward and full reverse, around
 *   the target speed. It will be loud and the wheel will shake.
 *   1. Pick "AutoTune Pollen Flywheel" or "AutoTune Nectar Flywheel"
 *      (group "Tuning") on the Driver Station and press INIT.
 *   2. During INIT you may edit TuningConfig on the Pulse dashboard.
 *      Values are read at START; edits after START need a restart.
 *   3. Press START and do not touch the robot. Relay test first
 *      (~10-30 s of oscillation), then a feedforward sweep (~5 s).
 *   4. When it finishes, telemetry prints a paste-ready line like:
 *        pollenPID = new FlywheelPIDF(pollenShooter, P, I, D, F);
 *      Paste that over the matching line in Teleop.init(), replacing the
 *      old (0, 0, 0, 100) gains. The same lines go to the robot log
 *      (tag "FlywheelAutoTune") in case telemetry scrolls away.
 *   5. Hold gamepad1 A to live-test the tuned gains before pasting.
 *      Release A and the motor stops.
 *
 * The target speed and ticks/rev come from TuningConfig and must match
 * TeleOp (currently 900 ticks/sec, 28 ticks/rev, both wheels).
 * Gains are converted to REV hub units by AutoTuneGains.
 */
abstract class FlywheelAutoTuneOpMode extends LinearOpMode {

    /** Index of "PD (classic ZN)" in FtcAutoTune's candidate list,
     *  the library's recommended default for velocity/flywheels. */
    static final int CLASSIC_ZN = 4;

    /** "Pollen" or "Nectar" — used in telemetry and the paste line. */
    abstract String label();

    /** Hardware config name, exactly as TeleOp spells it. */
    abstract String motorName();

    /** Motor direction exactly as TeleOp runs it. TeleOp sets no direction
     *  on the shooters, so this is FORWARD. If TeleOp ever reverses a
     *  shooter, change it here too or the gains are for the wrong spin. */
    abstract DcMotorSimple.Direction direction();

    /** TeleOp variable name for the paste line, e.g. "pollenPID". */
    abstract String pidVariable();

    /** TeleOp motor variable name for the paste line, e.g. "pollenShooter". */
    abstract String motorVariable();

    @Override
    public void runOpMode() {
        telemetry = new AutoTuneTelemetry(hardwareMap, telemetry);

        double targetTicks = TuningConfig.TARGET_TICKS_PER_SEC;
        double ticksPerRev = TuningConfig.TICKS_PER_REV;

        telemetry.addLine("=== FtcAutoTune: " + label() + " flywheel ===");
        telemetry.addLine("Robot on blocks, NO BALLS loaded.");
        telemetry.addData("Motor", "%s (%s)", motorName(), direction());
        telemetry.addData("Target", "%.0f ticks/s (about %.0f RPM), from TuningConfig",
                targetTicks, AutoTuneGains.ticksPerSecToRpm(targetTicks, ticksPerRev));
        telemetry.addLine("TuningConfig is read at START: edit it on Pulse now.");
        telemetry.addLine("Edits after START need a restart of this OpMode.");
        telemetry.addLine("Press START. The relay test runs automatically.");
        telemetry.update();

        // INIT phase: nothing spins yet.
        waitForStart();
        if (isStopRequested()) return;

        // Built after START so TuningConfig edits made during INIT count.
        PIDMaster pid = new PIDMaster(
                hardwareMap, motorName(), direction() == DcMotorSimple.Direction.REVERSE, false,
                targetTicks,
                AutoTuneGains.rpmToTicksPerSec(TuningConfig.VELOCITY_HYSTERESIS_RPM, ticksPerRev),
                TuningConfig.RELAY_AMPLITUDE, TuningConfig.CYCLES_TO_COLLECT, TuningConfig.CYCLES_TO_IGNORE,
                TuningConfig.RELAY_TEST_TIMEOUT_S, TuningConfig.FEEDFORWARD_TEST_POWERS,
                TuningConfig.FEEDFORWARD_SETTLE_TIME_S, TuningConfig.TUNE_INTEGRAL_TERM,
                ticksPerRev);
        // PIDMaster's relay timeout counts from INIT, so restart the clock.
        resetRuntime();

        // Run the test: relay oscillation first, then feedforward sweep.
        while (opModeIsActive() && !pid.isTuningComplete()) {
            pid.tuningStep(getRuntime());
            for (String line : pid.getTelemetryLines()) telemetry.addLine(line);
            telemetry.update();
        }

        // Convert the winning candidate to hub gains and build the paste line.
        List<String> paste = new ArrayList<>();
        if (pid.isTuningSuccessful()) {
            paste = pasteLines(pid.getSnapshot());
            for (String l : paste) RobotLog.ii("FlywheelAutoTune", l);
        }

        while (opModeIsActive()) {
            if (!pid.isTuningSuccessful()) {
                for (String line : pid.getTelemetryLines()) telemetry.addLine(line);
            } else {
                for (String line : pid.getResultTelemetryLines()) telemetry.addLine(line);
                telemetry.addLine();
                telemetry.addLine("=== Paste over the " + pidVariable() + " line in Teleop.init() ===");
                telemetry.addLine("(also in the robot log, tag FlywheelAutoTune)");
                for (String l : paste) telemetry.addLine(l);
                // Hold A to live-test with the library's own controller.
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

    /** Builds the paste-ready TeleOp line from the classic-ZN candidate. */
    private List<String> pasteLines(JSONObject snap) {
        List<String> out = new ArrayList<>();
        JSONArray candidates = snap.optJSONArray("candidates");
        double kF = snap.optDouble("kF", Double.NaN);
        if (candidates == null || candidates.length() <= CLASSIC_ZN || !(kF > 0)) {
            out.add("// " + label() + ": no usable result from the sweep; nothing to paste.");
            out.add("// Check the wheel can reach the target speed, then run it again.");
            return out;
        }
        JSONObject c = candidates.optJSONObject(CLASSIC_ZN);
        AutoTuneGains.HubGains g = AutoTuneGains.toHubGains(
                c.optDouble("kP"), c.optDouble("kI"), c.optDouble("kD"), kF);
        out.add(String.format(Locale.ROOT,
                "// %s gains from FtcAutoTune v1.4.3 (%s candidate, target %.0f ticks/s).",
                label(), c.optString("label"), TuningConfig.TARGET_TICKS_PER_SEC));
        out.add(String.format(Locale.ROOT, "%s = new FlywheelPIDF(%s, %.4f, %.4f, %.4f, %.4f);",
                pidVariable(), motorVariable(), g.kP, g.kI, g.kD, g.kF));
        return out;
    }
}
