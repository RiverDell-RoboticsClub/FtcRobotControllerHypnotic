package org.firstinspires.ftc.teamcode.subsystems.shooting;

/*
 * FlywheelController — custom PIDF flywheel velocity controller, brought over
 * from MAINHORS26 (last year's robot) to replace the SDK setVelocity() control
 * Hypnotic was running through FlywheelPIDF, which called the hub's
 * setVelocity() with all-zero PIDF coefficients.
 *
 * Why not setVelocity()? The hub's default velocity gains droop under load,
 * recover slowly after each shot, and have no battery-voltage compensation,
 * so shot speed sags as the battery drops through a match. This controller
 * runs its own loop in RPM with:
 *   - voltage-compensated feedforward (the big term — get this right first)
 *   - PID on top for recovery after a shot, integral clamped (anti-windup)
 *   - low-pass filtered RPM measurement
 *   - a proper +/-50 RPM at-speed check for gating shots
 *
 * Hypnotic has TWO separate single-motor flywheels (pollenShooter and
 * nectarShooter), so TeleOp creates TWO instances of this class (one per
 * wheel). The two gain sets below were "close shot / far shot" on
 * MAINHORS26; here they are repurposed as
 *   CLOSE set = POLLEN wheel   (target 1900 RPM, below the switch threshold)
 *   FAR   set = NECTAR wheel   (target 1950 RPM, above the switch threshold)
 * so each wheel can be tuned independently live in Panels (@Configurable).
 * Both targets sit either side of the old 900 ticks/sec (~1929 RPM at
 * 28 ticks/rev) both wheels used before, purely so each wheel keeps its
 * own gain set. If you move a target across RPM_SWITCH_THRESHOLD, that
 * wheel starts using the other wheel's gains — move the threshold too.
 *
 * TUNING: run the FtcAutoTune OpModes first ("AutoTune Pollen Flywheel" /
 * "AutoTune Nectar Flywheel", group Tuning) — they measure Ku/Tu and the feedforward
 * on the real wheel and print paste-ready CLOSE_/FAR_ gain lines. Manual fallback:
 * TUNING BY HAND (do this on the robot, feedforward FIRST):
 *   1. Measure true max velocity: full power, note ticks/sec + battery volts.
 *      Set ffReferenceMaxTicksPerSec to the measured max (~2550 expected from
 *      the old kV tuning) and ffReferenceVoltage to the voltage during the
 *      test. Keep kF = 1.0. Feedforward alone should then hold within ~5%
 *      of target at any battery level.
 *   2. Raise kP from the 0.0005 starting point until recovery after a shot is
 *      snappy without oscillation.
 *   3. Add small kI (starting 0.0005) only to erase remaining droop.
 *   4. kD stays ~0 — encoder velocity noise makes derivative harmful here.
 * The gains below are STARTING POINTS for a single-motor wheel, not tuned
 * values. MAINHORS26's dual-motor gains do not transfer directly.
 */

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;


@Configurable
public class FlywheelController {

    private final DcMotorEx shooter;
    private final DcMotor shooter2; // mirrors power (opposite direction via motor direction)
    private final Telemetry telemetry; // nullable
    private final VoltageSensor voltageSensor; // nullable
    private final ElapsedTime timer = new ElapsedTime();


    // Encoder ticks per one full flywheel revolution. 28 = goBILDA 6000 RPM motor.
    // CHANGE THIS if you swap to a different motor, or every RPM number will be wrong.
    @Sorter(sort = 1) public static double TICKS_PER_REV = 28.0;

    // --- RPM threshold for switching between CLOSE and FAR PIDF coefficients ---
    // Targets BELOW this RPM use the CLOSE gain set, targets at/above use FAR.
    // Hypnotic: pollen target 1900 -> CLOSE gains. Nectar target 1950 -> FAR gains.
    // If you change a target RPM in TeleOp, keep it on the correct side of this line,
    // or that wheel will suddenly use the other wheel's gains.
    @Sorter(sort = 2) public static double RPM_SWITCH_THRESHOLD = 1925;

    // --- CLOSE PIDF coefficients = POLLEN wheel (target RPM below threshold) ---
    // ===== CLOSE gain set = POLLEN wheel =====
    // kP: power added per RPM of error. Bigger = snappier recovery after a shot,
    // too big = oscillation (speed wobbles above/below target).
    @Sorter(sort = 3) public static double CLOSE_kP = 0.0005; // POLLEN starting gain — tune on robot
    // kI: power added per RPM-second of accumulated error. Erases steady droop
    // (wheel sitting a bit under target forever). Too big = slow overshoot wobble.
    @Sorter(sort = 4) public static double CLOSE_kI = 0.0005;
    // kD: power per RPM/second the error is changing. Usually 0 on flywheels —
    // encoder velocity is noisy and derivative amplifies noise.
    @Sorter(sort = 5) public static double CLOSE_kD = 0.0;
    // kF: scales the feedforward (the "expected power" term). Keep 1.0 and tune
    // ffReferenceMaxTicksPerSec instead — see tuning notes at the top of the file.
    @Sorter(sort = 6) public static double CLOSE_kF = 1.0;
    // Cap on the integral accumulator so it can't wind up huge while spinning up
    // and then overshoot. Rarely needs changing.
    @Sorter(sort = 7) public static double CLOSE_integralLimit = 50;
    // Smoothing for the derivative term (0..1, higher = smoother/slower). Only
    // matters if kD is non-zero.
    @Sorter(sort = 8) public static double CLOSE_derivativeAlpha = 0.9;
    // Smoothing for the measured RPM (0..1, 1 = no smoothing). Lower = steadier
    // reading but slower to notice real speed changes.
    @Sorter(sort = 9) public static double CLOSE_rpmFilterAlpha = 0.72;
    // Smoothing for the power sent to the motor (0..1, 1 = no smoothing). Lower =
    // gentler power changes, slower response.
    @Sorter(sort = 10) public static double CLOSE_powerSmoothingAlpha = 0.5;
    // Battery voltage at which ffReferenceMaxTicksPerSec was measured. The
    // controller scales feedforward by (live voltage / this), so shot speed holds
    // as the battery drains. AutoTune prints 12.0 here — paste it as printed.
    @Sorter(sort = 11) public static double CLOSE_ffReferenceVoltage = 12.8;
    // Wheel's max speed in encoder ticks/sec at full power and the reference
    // voltage above. THE most important tuning number: feedforward power is
    // targetTicks / this. Measure at full power, or let AutoTune fit it.
    @Sorter(sort = 12) public static double CLOSE_ffReferenceMaxTicksPerSec = 2550;
    // "At speed" window: within this many RPM of target counts as ready to shoot.
    // Tighter = more consistent shots but gate opens later/less often.
    @Sorter(sort = 13) public static double CLOSE_rpmTolerance = 50.0;

    // --- FAR PIDF coefficients = NECTAR wheel (target RPM at or above threshold) ---
    // ===== FAR gain set = NECTAR wheel =====
    // Same meanings as the CLOSE fields above, tuned separately for this wheel.
    @Sorter(sort = 14) public static double FAR_kP = 0.0005; // NECTAR starting gain — tune on robot
    @Sorter(sort = 15) public static double FAR_kI = 0.0005;
    @Sorter(sort = 16) public static double FAR_kD = 0.0;
    @Sorter(sort = 17) public static double FAR_kF = 1.0;
    @Sorter(sort = 18) public static double FAR_integralLimit = 50;
    @Sorter(sort = 19) public static double FAR_derivativeAlpha = 0.72;
    @Sorter(sort = 20) public static double FAR_rpmFilterAlpha = 0.9;
    @Sorter(sort = 21) public static double FAR_powerSmoothingAlpha = 0.55555;
    @Sorter(sort = 22) public static double FAR_ffReferenceVoltage = 12.8;
    @Sorter(sort = 23) public static double FAR_ffReferenceMaxTicksPerSec = 2550; // measure true max at full power and update
    @Sorter(sort = 24) public static double FAR_rpmTolerance = 50.0;

    // --- Target RPM presets ---
    // Default close/far targets. NOTE: TeleOp sets its own targets
    // (POLLEN_TARGET_RPM / NECTAR_TARGET_RPM in TeleOpBadWolf) — change the
    // speed there for TeleOp. These values are what the AutoTune OpModes read,
    // so keep them matching TeleOp or AutoTune tunes at the wrong speed.
    @Sorter(sort = 25) public static double closeRPM = 1900; // pollen target (old code: 900 ticks/sec = ~1929 RPM)
    @Sorter(sort = 26) public static double farRPM = 1950; // nectar target (old code: 900 ticks/sec = ~1929 RPM)


    @Sorter(sort = 31) public static double rpmTolerance = 50.00;


    // Legacy variable mapped to new
    public static double TARGET_RPM_CLOSE;
    public static double TARGET_RPM_FAR;
    public static double TARGET_TOLERANCE_RPM;

    // static initializer must be inside the class
    static {
        TARGET_RPM_CLOSE = closeRPM;
        TARGET_RPM_FAR = farRPM;
        TARGET_TOLERANCE_RPM = rpmTolerance;
    }

    // --- Internal state ---
    private double targetRpm = closeRPM;
    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double lastDerivativeEstimate = 0.0;
    private int lastPos = 0;
    private double currentRpm = 0.0;
    private double lastAppliedPower = 0.0;

    // Track which coefficient set is currently active
    private boolean usingFarCoefficients = false;

    // legacy controls
    private boolean shooterOn = true;
    private boolean lastAtTarget = false;
    private boolean justReachedTargetFlag = false;
    private boolean leftTriggerLast = false;
    private double savedTargetBeforeTrigger = -1.0;
    private boolean savedShooterOnBeforeTrigger = false;

    public FlywheelController(DcMotor shooter, DcMotor shooter2, Telemetry telemetry, VoltageSensor voltageSensor) {
        if (!(shooter instanceof DcMotorEx)) {
            throw new IllegalArgumentException("Primary shooter must be a DcMotorEx");
        }
        this.shooter = (DcMotorEx) shooter;
        this.shooter2 = shooter2;
        this.telemetry = telemetry;
        this.voltageSensor = voltageSensor;

        try {
            this.shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            this.shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            this.shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        } catch (Exception e) {
            if (telemetry != null) telemetry.addData("Flywheel.init", "primary cfg failed: " + e.getMessage());
        }

        if (this.shooter2 != null) {
            try {
                this.shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                this.shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // mirror mode (no encoder)
            } catch (Exception e) {
                if (telemetry != null) telemetry.addData("Flywheel.init", "secondary cfg failed: " + e.getMessage());
            }
        }



        timer.reset();
        lastPos = this.shooter.getCurrentPosition();
    }

    // Backward-compatible ctor for existing single-motor call sites.
    public FlywheelController(DcMotor shooter, Telemetry telemetry, VoltageSensor voltageSensor) {
        this(shooter, null, telemetry, voltageSensor);
    }

// Legacy constructors kept so old call sites still compile.
    public FlywheelController(DcMotor shooter, DcMotor shooter2, Telemetry telemetry) {
        this(shooter, shooter2, telemetry, null);
    }

    public FlywheelController(DcMotor shooter, Telemetry telemetry) {
        this(shooter, null, telemetry, null);
    }

    /** Sets the speed this wheel should hold, in RPM. 0 = stop.
     *  Changing the target resets PID memory so stale error doesn't kick. */
    public void setTargetRpm(double rpm) {
        if (rpm != targetRpm) {
          //reset on setpoint changes
            integralSum = 0.0;
            lastError = 0.0;
            lastDerivativeEstimate = 0.0;
        }
        targetRpm = rpm;
    }

    public double getTargetRpm() { return targetRpm; }

    /** True when the wheel is within the tolerance window of its target.
     *  TeleOp uses this to decide when the gate may open. */
    public boolean isAtSpeed() {
        double tolerance = getActiveRpmTolerance();
        // Error: positive = wheel too slow (add power), negative = too fast.
        double error = targetRpm - currentRpm;
        return Math.abs(error) <= tolerance;
    }

    /**
     * Determines whether to use FAR or CLOSE coefficients based on target RPM.
     * @return true if using FAR coefficients, false if using CLOSE coefficients
     *
     */
    private boolean shouldUseFarCoefficients() {
        return targetRpm >= RPM_SWITCH_THRESHOLD;
    }

    // --- Active coefficient getters (switch based on target RPM) ---
    private double getActiveKp() {
        return shouldUseFarCoefficients() ? FAR_kP : CLOSE_kP;
    }

    private double getActiveKi() {
        return shouldUseFarCoefficients() ? FAR_kI : CLOSE_kI;
    }

    private double getActiveKd() {
        return shouldUseFarCoefficients() ? FAR_kD : CLOSE_kD;
    }

    private double getActiveKf() {
        return shouldUseFarCoefficients() ? FAR_kF : CLOSE_kF;
    }

    private double getActiveIntegralLimit() {
        return shouldUseFarCoefficients() ? FAR_integralLimit : CLOSE_integralLimit;
    }

    private double getActiveDerivativeAlpha() {
        return shouldUseFarCoefficients() ? FAR_derivativeAlpha : CLOSE_derivativeAlpha;
    }

    private double getActiveRpmFilterAlpha() {
        return shouldUseFarCoefficients() ? FAR_rpmFilterAlpha : CLOSE_rpmFilterAlpha;
    }

    private double getActivePowerSmoothingAlpha() {
        return shouldUseFarCoefficients() ? FAR_powerSmoothingAlpha : CLOSE_powerSmoothingAlpha;
    }

    private double getActiveFfReferenceVoltage() {
        return shouldUseFarCoefficients() ? FAR_ffReferenceVoltage : CLOSE_ffReferenceVoltage;
    }

    private double getActiveFfReferenceMaxTicksPerSec() {
        return shouldUseFarCoefficients() ? FAR_ffReferenceMaxTicksPerSec : CLOSE_ffReferenceMaxTicksPerSec;
    }

    private double getActiveRpmTolerance() {
        return shouldUseFarCoefficients() ? FAR_rpmTolerance : CLOSE_rpmTolerance;
    }

    /**
     * THE control loop. Call this every TeleOp loop for each wheel.
     * Each call: measure RPM -> compare to target -> compute power -> set motor.
     * Power = feedforward (expected power for this speed, battery-compensated)
     *       + kP * error + kI * accumulated error + kD * error change rate.
     */
    public void update() {
        // Which gain set applies depends on the target (see RPM_SWITCH_THRESHOLD).
        // Switching sets resets the integral so old accumulated error from the
        // other wheel's tuning doesn't kick the power.
        boolean shouldUseFar = shouldUseFarCoefficients();
        if (shouldUseFar != usingFarCoefficients) {
            // Reset integral when switching coefficient sets to prevent windup
            integralSum = 0.0;
            lastDerivativeEstimate = 0.0;
            usingFarCoefficients = shouldUseFar;
        }

        // dt = seconds since the last update() call. PID math needs real time,
        // because loop speed varies.
        double dt = timer.seconds();
        if (dt <= 0) dt = 1e-3; // avoid div/0

        double currentRpmNow = getCurrentRpm(dt);
        // Low-pass filter on measured RPM (alpha=1 => no filtering)
        double activeRpmFilterAlpha = getActiveRpmFilterAlpha();
        currentRpm = activeRpmFilterAlpha * currentRpmNow + (1.0 - activeRpmFilterAlpha) * currentRpm;

        timer.reset();

        // Error: positive = wheel too slow (add power), negative = too fast.
        double error = targetRpm - currentRpm;

        // Get active coefficients
        double activeKp = getActiveKp();
        double activeKi = getActiveKi();
        double activeKd = getActiveKd();
        double activeKf = getActiveKf();
        double activeIntegralLimit = getActiveIntegralLimit();
        double activeDerivativeAlpha = getActiveDerivativeAlpha();
        double activePowerSmoothingAlpha = getActivePowerSmoothingAlpha();
        double activeFfReferenceVoltage = getActiveFfReferenceVoltage();
        double activeFfReferenceMaxTicksPerSec = getActiveFfReferenceMaxTicksPerSec();

        // Integral: accumulates error over time. If the wheel sits 30 RPM low
        // forever, this keeps growing until kI * integral cancels the droop.
        // Clamped so spin-up (huge error for ~1s) can't wind it up and overshoot.
        integralSum += error * dt;
        if (integralSum > activeIntegralLimit) integralSum = activeIntegralLimit;
        if (integralSum < -activeIntegralLimit) integralSum = -activeIntegralLimit;

        // Derivative: how fast the error is changing, smoothed because raw
        // encoder velocity jumps around. Only used if kD is non-zero.
        double rawDeriv = (error - lastError) / dt;
        double deriv = activeDerivativeAlpha * lastDerivativeEstimate + (1.0 - activeDerivativeAlpha) * rawDeriv;
        lastDerivativeEstimate = deriv;

        // Feedforward: the power we EXPECT this speed to need, before PID fixes
        // the leftover error. A motor's max speed scales with battery voltage,
        // so maxTicksPerSec is scaled by live voltage — at 11 V the same target
        // correctly gets more power than at 13 V. This term does most of the work;
        // PID only trims. If shots are consistently weak/strong at every battery
        // level, ffReferenceMaxTicksPerSec is the number to fix.
        double voltage = getBatteryVoltage();
        double maxTicksPerSec = (voltage / activeFfReferenceVoltage) * activeFfReferenceMaxTicksPerSec;
        if (maxTicksPerSec < 1e-3) maxTicksPerSec = 1e-3;
        double targetTicksPerSec = (targetRpm * TICKS_PER_REV) / 60.0;
        double ff = (targetTicksPerSec / maxTicksPerSec) * activeKf; // kF is a gain on the fraction

        // Total power = feedforward + P + I + D.
        double out = ff + (activeKp * error) + (activeKi * integralSum) + (activeKd * deriv);

        // Clamp to [-1, 1]
        out = Math.max(-1.0, Math.min(1.0, out));

        // Shooter switched off (button released) = no power, wheel coasts down.
        if (!shooterOn) out = 0.0;

        // Optional power smoothing (alpha=1 => no smoothing)
        double smoothedOut = activePowerSmoothingAlpha * out + (1.0 - activePowerSmoothingAlpha) * lastAppliedPower;

        // Apply to motors (shooter2 uses motor direction for opposite spin)
        try {
            shooter.setPower(smoothedOut);
        } catch (Exception e) {
            if (telemetry != null) telemetry.addData("Flywheel.power", "primary setPower failed: " + e.getMessage());
        }

        if (shooter2 != null) {
            try {
                shooter2.setPower(smoothedOut); // same magnitude; opposite comes from hardware direction
            } catch (Exception e) {
                if (telemetry != null) telemetry.addData("Flywheel.power", "secondary setPower failed: " + e.getMessage());
            }
        }

        lastAppliedPower = smoothedOut;
        lastError = error;

        // At-target detection (rising edge sets justReachedTargetFlag)
        double activeTolerance = getActiveRpmTolerance();
        boolean atTargetNow = Math.abs(error) <= activeTolerance;
        if (atTargetNow && !lastAtTarget) {
            justReachedTargetFlag = true;
        }
        lastAtTarget = atTargetNow;

        // --- Telemetry: show which coefficient set is active ---
        if (telemetry != null) {
            telemetry.addData("PIDF Mode", usingFarCoefficients ? "FAR" : "CLOSE");
        }
    }

    private double getBatteryVoltage() {
        try {
            if (voltageSensor != null) {
                double v = voltageSensor.getVoltage();
                if (v > 1e-3) return v;
            }
        } catch (Exception ignored) {}
        return 11.0; // fallback
    }

    /** Reads the encoder velocity and converts ticks/sec -> RPM. */
    private double getCurrentRpm(double dtSeconds) {
        // Prefer built-in velocity if available; fallback to position diff
        double ticksPerSecond;
        try {
            ticksPerSecond = shooter.getVelocity(); // ticks/sec
            lastPos = shooter.getCurrentPosition();
        } catch (Exception e) {
            int pos = shooter.getCurrentPosition();
            int delta = pos - lastPos;
            lastPos = pos;
            double dt = (dtSeconds <= 0) ? 1e-3 : dtSeconds;
            ticksPerSecond = delta / dt;
        }
        return (ticksPerSecond * 60.0) / TICKS_PER_REV;
    }

    // Convenience: set close/far modes
    public void setCloseMode() { setTargetRpm(closeRPM); }
    public void setFarMode()   { setTargetRpm(farRPM); }

    // --- Legacy API shims (for existing callers) ---
    public void setTargetRPM(double rpm) { setTargetRpm(rpm); }
    public double getTargetRPM() { return getTargetRpm(); }
    public void adjustTargetRPM(double delta) { setTargetRpm(Math.max(0.0, targetRpm + delta)); }
    public void setModeFar(boolean far) { setTargetRpm(far ? farRPM : closeRPM); }
    public void toggleShooterOn() { shooterOn = !shooterOn; }
    public void setShooterOn(boolean on) { shooterOn = on; }
    public boolean isShooterOn() { return shooterOn; }
    public double getCurrentRPM() { return currentRpm; }
    public double getLastAppliedPower() { return lastAppliedPower; }
    public boolean isAtTarget() { return isAtSpeed(); }

    /**
     * Returns true if currently using FAR coefficients, false if using CLOSE coefficients.
     */
    public boolean isUsingFarCoefficients() { return usingFarCoefficients; }

    /**
     * Returns the current RPM switch threshold.
     */
    public double getRpmSwitchThreshold() { return RPM_SWITCH_THRESHOLD; }

    public boolean justReachedTarget() {
        if (justReachedTargetFlag) {
            justReachedTargetFlag = false;
            return true;
        }
        return false;
    }

    /**
     * Preserve the left-trigger behavior from the prior controller:
     * - on press:  save previous target and set low intake target
     * - on release: restore previous target and shooter state
     *
     * FIX: Actually restore savedTargetBeforeTrigger on release.
     * Previously the saved RPM was never applied back, so the
     * flywheel stayed at whatever RPM was set during the trigger
     * press.
     */
    public void handleLeftTrigger(boolean leftTriggerNow) {
        if (leftTriggerNow && !leftTriggerLast) {
            savedTargetBeforeTrigger = targetRpm;
            savedShooterOnBeforeTrigger = shooterOn;
            shooterOn = true;
        } else if (!leftTriggerNow && leftTriggerLast) {
            // FIX: restore the saved RPM target
            if (savedTargetBeforeTrigger >= 0.0) {
                setTargetRpm(savedTargetBeforeTrigger);
                savedTargetBeforeTrigger = -1.0;
            }
            shooterOn = savedShooterOnBeforeTrigger;
            savedShooterOnBeforeTrigger = false;
        }
        leftTriggerLast = leftTriggerNow;
    }

    // Legacy overload to match old update signature
    public void update(long ignoredNowMs, boolean ignoredCalibPressed) {
        update();
    }

    // Runtime tuning of the tolerance for rumble/vibrate trigger
    public void setTargetToleranceRpm(double tolerance) {
        if (tolerance < 0) tolerance = 0;
        // Update both CLOSE and FAR tolerances
        CLOSE_rpmTolerance = tolerance;
        FAR_rpmTolerance = tolerance;
        rpmTolerance = tolerance;
        TARGET_TOLERANCE_RPM = tolerance; // keep dashboard in sync if changed programmatically
    }

    public double getTargetToleranceRpm() {
        return getActiveRpmTolerance();
    }
}