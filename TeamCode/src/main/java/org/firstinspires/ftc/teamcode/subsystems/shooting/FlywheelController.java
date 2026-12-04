package org.firstinspires.ftc.teamcode.subsystems.shooting;

import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;


public class FlywheelController {

    public static final String TUNING_PREFERENCES = "flywheel_tuning";
    public static final double DEFAULT_KP = 0.00165;
    public static final double DEFAULT_KI = 0.0027;
    public static final double DEFAULT_KD = 0.00001;
    public static final double DEFAULT_KF = 1.72;
    public static final double DEFAULT_TARGET_RPM = 2360.0;

    private final DcMotorEx shooter;
    private final DcMotor shooter2; // mirrors power (opposite direction via motor direction)
    private final Telemetry telemetry; // nullable
    private final VoltageSensor voltageSensor; // nullable
    private final ElapsedTime timer = new ElapsedTime();
    public static double TICKS_PER_REV = 28.0;

    // PIDF coefficients and target RPM for this flywheel.
    public double kP = DEFAULT_KP;
    public double kI = DEFAULT_KI;
    public double kD = DEFAULT_KD;
    public double kF = DEFAULT_KF;
    public double integralLimit = 50;
    public double derivativeAlpha = 0.9;
    public double rpmFilterAlpha = 0.72;
    public double powerSmoothingAlpha = 0.5;
    public double ffReferenceVoltage = 12.8;
    public double ffReferenceMaxTicksPerSec = 4600;
    public double rpmTolerance = 50.00;

    // --- Internal state ---
    private double targetRpm = DEFAULT_TARGET_RPM;
    private double lastError = 0.0;
    private double integralSum = 0.0;
    private double lastDerivativeEstimate = 0.0;
    private int lastPos = 0;
    private double currentRpm = 0.0;
    private double lastAppliedPower = 0.0;

    // legacy controls
    private boolean shooterOn = true;
    private boolean lastAtTarget = false;
    private boolean justReachedTargetFlag = false; //ok dude what
    private boolean leftTriggerLast = false;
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

//legacy compatablity
    public FlywheelController(DcMotor shooter, DcMotor shooter2, Telemetry telemetry) {
        this(shooter, shooter2, telemetry, null);
    }

    public FlywheelController(DcMotor shooter, Telemetry telemetry) {
        this(shooter, null, telemetry, null);
    }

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

    public void loadSavedTuning(SharedPreferences preferences, String wheelKey) {
        kP = readSavedGain(preferences, wheelKey + ".kP", DEFAULT_KP);
        kI = readSavedGain(preferences, wheelKey + ".kI", DEFAULT_KI);
        kD = readSavedGain(preferences, wheelKey + ".kD", DEFAULT_KD);
        kF = readSavedGain(preferences, wheelKey + ".kF", DEFAULT_KF);
    }

    private double readSavedGain(SharedPreferences preferences, String key, double defaultValue) {
        long defaultBits = Double.doubleToLongBits(defaultValue);
        double value = Double.longBitsToDouble(preferences.getLong(key, defaultBits));
        return Double.isFinite(value) && value >= 0.0 ? value : defaultValue;
    }

    public boolean isAtSpeed() {
        double error = targetRpm - currentRpm;
        return Math.abs(error) <= rpmTolerance;
    }

    public void update() {
        double dt = timer.seconds();
        if (dt <= 0) dt = 1e-3; // avoid div/0

        double currentRpmNow = getCurrentRpm(dt);
        // Low-pass filter on measured RPM (alpha=1 => no filtering)
        currentRpm = rpmFilterAlpha * currentRpmNow + (1.0 - rpmFilterAlpha) * currentRpm;

        timer.reset();

        double error = targetRpm - currentRpm;

        // Integral with clamping
        integralSum += error * dt;
        if (integralSum > integralLimit) integralSum = integralLimit;
        if (integralSum < -integralLimit) integralSum = -integralLimit;

        // Derivative with low-pass on error change
        double rawDeriv = (error - lastError) / dt;
        double deriv = derivativeAlpha * lastDerivativeEstimate + (1.0 - derivativeAlpha) * rawDeriv;
        lastDerivativeEstimate = deriv;

        // Dynamic feedforward based on battery voltage and measured max ticks/sec
        double voltage = getBatteryVoltage();
        double maxTicksPerSec = (voltage / ffReferenceVoltage) * ffReferenceMaxTicksPerSec;
        if (maxTicksPerSec < 1e-3) maxTicksPerSec = 1e-3;
        double targetTicksPerSec = (targetRpm * TICKS_PER_REV) / 60.0;
        double ff = (targetTicksPerSec / maxTicksPerSec) * kF;

        // PIDF output
        double out = ff + (kP * error) + (kI * integralSum) + (kD * deriv);

        // Clamp to [-1, 1]
        out = Math.max(-1.0, Math.min(1.0, out));

        if (!shooterOn) out = 0.0;

        // Optional power smoothing (alpha=1 => no smoothing)
        double smoothedOut = powerSmoothingAlpha * out + (1.0 - powerSmoothingAlpha) * lastAppliedPower;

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
        boolean atTargetNow = Math.abs(error) <= rpmTolerance;
        if (atTargetNow && !lastAtTarget) {
            justReachedTargetFlag = true;
        }
        lastAtTarget = atTargetNow;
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

    // --- Legacy API shims (for existing callers) ---
    public void setTargetRPM(double rpm) { setTargetRpm(rpm); }
    public double getTargetRPM() { return getTargetRpm(); }
    public void adjustTargetRPM(double delta) { setTargetRpm(Math.max(0.0, targetRpm + delta)); }
    public void toggleShooterOn() { shooterOn = !shooterOn; }
    public void setShooterOn(boolean on) { shooterOn = on; }
    public boolean isShooterOn() { return shooterOn; }
    public double getCurrentRPM() { return currentRpm; }
    public double getLastAppliedPower() { return lastAppliedPower; }
    public boolean isAtTarget() { return isAtSpeed(); }

    public boolean justReachedTarget() {
        if (justReachedTargetFlag) {
            justReachedTargetFlag = false;
            return true;
        }
        return false;
    }

    /** Forces the shooter on while the trigger is held, then restores its prior state. */
    public void handleLeftTrigger(boolean leftTriggerNow) {
        if (leftTriggerNow && !leftTriggerLast) {
            savedShooterOnBeforeTrigger = shooterOn;
            shooterOn = true;
        } else if (!leftTriggerNow && leftTriggerLast) {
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
        rpmTolerance = tolerance;
    }

    public double getTargetToleranceRpm() {
        return rpmTolerance;
    }
}
