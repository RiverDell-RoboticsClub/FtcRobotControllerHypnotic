package org.firstinspires.ftc.teamcode.teleop;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.subsystems.shooting.FlywheelController;

/*
 * This OpMode runs a relay-based auto-tuning test on each flywheel motor in sequence.
 * It measures the oscillation amplitude and period, then calculates PIDF gains using
 * the Ziegler-Nichols method. The calculated gains are saved to SharedPreferences for
 * use by the Teleop OpMode on its next start.
 */


@TeleOp(name = "Flywheel Auto Tuner", group = "Diagnostics")
public class FlywheelAutoTuner extends OpMode {
    private static final int CYCLES_TO_MEASURE = 6;
    private static final int MAX_REJECTED_CYCLES = 8;
    private static final long SETTLE_TIME_MS = 3500L;
    private static final long PHASE_ADJUSTMENT_INTERVAL_MS = 3500L;
    private static final long MOTOR_TIMEOUT_MS = 25000L;
    private static final long BETWEEN_MOTORS_MS = 750L;
    private static final double RELAY_AMPLITUDE = 0.12;
    private static final double POWER_ADJUSTMENT = 0.04;
    private static final double SWITCH_BAND_RPM = 40.0;
    private static final double MAX_TEST_RPM_MULTIPLIER = 1.30;
    private static final double MIN_OSCILLATION_AMPLITUDE_RPM = 20.0;
    private static final double MAX_KF = 6.0;

    private final String[] wheelKeys = {"pollen", "nectar"};
    private final String[] wheelNames = {"Pollen", "Nectar"};
    private final String[] results = {"Pending", "Pending"};

    private DcMotorEx[] motors;
    private VoltageSensor voltageSensor;
    private SharedPreferences tuningPreferences;

    private int activeWheel = -1;
    private boolean waitingForNextWheel;
    private boolean finished;
    private long nextWheelStartMs;
    private long wheelStartMs;
    private long lastLoopMs;
    private long phaseStartMs;

    private double targetRpm;
    private double highPower;
    private double lowPower;
    private double appliedPower;
    private boolean commandingHighPower;
    private boolean measurementStarted;
    private long lastCycleBoundaryMs;
    private double cyclePeakRpm;
    private double cycleTroughRpm;
    private double cyclePowerTime;
    private double cycleDuration;
    private double amplitudeSum;
    private double periodSum;
    private double averagePowerSum;
    private int measuredCycles;
    private int rejectedCycles;

    @Override
    public void init() {
        motors = new DcMotorEx[] {
                hardwareMap.get(DcMotorEx.class, "pollenShooter"),
                hardwareMap.get(DcMotorEx.class, "nectarShooter")
        };

        for (DcMotorEx motor : motors) {
            motor.setPower(0.0);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        java.util.Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        voltageSensor = sensors.hasNext() ? sensors.next() : null;
        tuningPreferences = hardwareMap.appContext.getSharedPreferences(
                FlywheelController.TUNING_PREFERENCES,
                Context.MODE_PRIVATE);

        telemetry.addLine("On Start, each flywheel spins through an automatic tuning test.");
        telemetry.addLine("Clear both wheels and keep hands/game pieces away before starting.");
        telemetry.addLine("Tuning is sequential: pollen first, then nectar.");
        telemetry.update();
    }

    @Override
    public void start() {
        beginWheel(0, System.currentTimeMillis());
    }

    @Override
    public void loop() {
        long nowMs = System.currentTimeMillis();

        if (waitingForNextWheel && nowMs >= nextWheelStartMs) {
            beginWheel(activeWheel + 1, nowMs);
        }

        if (activeWheel >= 0 && !waitingForNextWheel && !finished) {
            updateTuning(nowMs);
        }

        for (int i = 0; i < results.length; i++) {
            telemetry.addData(wheelNames[i], results[i]);
        }
        if (activeWheel >= 0 && !finished && !waitingForNextWheel) {
            telemetry.addData("Tuning now", wheelNames[activeWheel]);
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Test cycles", "%d / %d", measuredCycles, CYCLES_TO_MEASURE);
        }
        if (finished) {
            telemetry.addLine("Tuning complete. Saved results are loaded by Teleop on its next start.");
        }
        telemetry.update();
    }

    private void beginWheel(int wheelIndex, long nowMs) {
        if (wheelIndex >= motors.length) {
            activeWheel = -1;
            waitingForNextWheel = false;
            finished = true;
            return;
        }

        activeWheel = wheelIndex;
        waitingForNextWheel = false;
        wheelStartMs = nowMs;
        lastLoopMs = nowMs;
        phaseStartMs = nowMs;
        targetRpm = FlywheelController.DEFAULT_TARGET_RPM;
        measurementStarted = false;
        lastCycleBoundaryMs = 0L;
        measuredCycles = 0;
        rejectedCycles = 0;
        amplitudeSum = 0.0;
        periodSum = 0.0;
        averagePowerSum = 0.0;
        cyclePowerTime = 0.0;
        cycleDuration = 0.0;
        cyclePeakRpm = 0.0;
        cycleTroughRpm = Double.POSITIVE_INFINITY;
        commandingHighPower = true;

        double voltage = readBatteryVoltage();
        double maxTicksPerSec = (voltage / 12.8) * 4600.0;
        double targetTicksPerSec = targetRpm * FlywheelController.TICKS_PER_REV / 60.0;
        double normalizedTarget = targetTicksPerSec / Math.max(maxTicksPerSec, 1.0);
        double baselinePower = normalizedTarget * FlywheelController.DEFAULT_KF;
        baselinePower = clamp(baselinePower, 0.15, 0.85);

        highPower = Math.min(0.95, baselinePower + RELAY_AMPLITUDE);
        lowPower = Math.max(0.05, baselinePower - RELAY_AMPLITUDE);
        if (highPower - lowPower < 0.10) {
            finishFailure("Insufficient relay power range; no gains saved.");
            return;
        }

        appliedPower = highPower;
        motors[activeWheel].setPower(appliedPower);
        results[activeWheel] = "Running test...";
    }

    private void updateTuning(long nowMs) {
        long elapsedMs = nowMs - wheelStartMs;
        if (elapsedMs >= MOTOR_TIMEOUT_MS) {
            finishFailure("Timed out before stable oscillations; no gains saved.");
            return;
        }

        final double rpm;
        try {
            double ticksPerSecond = motors[activeWheel].getVelocity();
            rpm = ticksPerSecond * 60.0 / FlywheelController.TICKS_PER_REV;
        } catch (RuntimeException exception) {
            finishFailure("Could not read motor velocity; no gains saved.");
            return;
        }

        if (rpm > targetRpm * MAX_TEST_RPM_MULTIPLIER) {
            finishFailure("Safety RPM limit reached; no gains saved.");
            return;
        }

        long loopDeltaMs = Math.max(0L, nowMs - lastLoopMs);
        lastLoopMs = nowMs;
        if (measurementStarted) {
            double deltaSeconds = loopDeltaMs / 1000.0;
            cyclePowerTime += appliedPower * deltaSeconds;
            cycleDuration += deltaSeconds;
        }

        if (commandingHighPower) {
            cyclePeakRpm = Math.max(cyclePeakRpm, rpm);
            if (rpm >= targetRpm + SWITCH_BAND_RPM) {
                commandingHighPower = false;
                phaseStartMs = nowMs;
                cycleTroughRpm = rpm;
                setAppliedPower(lowPower);
            }
        } else {
            cycleTroughRpm = Math.min(cycleTroughRpm, rpm);
            if (rpm <= targetRpm - SWITCH_BAND_RPM) {
                commandingHighPower = true;
                phaseStartMs = nowMs;
                completeLowToHighTransition(nowMs, elapsedMs);
                if (!finished && !waitingForNextWheel) {
                    setAppliedPower(highPower);
                }
            }
        }

        if (!measurementStarted && !finished && !waitingForNextWheel
                && nowMs - phaseStartMs >= PHASE_ADJUSTMENT_INTERVAL_MS) {
            adjustRelayPower(rpm, nowMs);
        }
    }

    private void adjustRelayPower(double rpm, long nowMs) {
        if (commandingHighPower && rpm < targetRpm + SWITCH_BAND_RPM) {
            if (highPower >= 0.95) {
                finishFailure("Could not reach target speed; no gains saved.");
                return;
            }
            highPower = Math.min(0.95, highPower + POWER_ADJUSTMENT);
            lowPower = Math.min(highPower - 0.10, lowPower + POWER_ADJUSTMENT);
            setAppliedPower(highPower);
        } else if (!commandingHighPower && rpm > targetRpm - SWITCH_BAND_RPM) {
            if (lowPower <= 0.05) {
                finishFailure("Could not slow to target speed; no gains saved.");
                return;
            }
            lowPower = Math.max(0.05, lowPower - POWER_ADJUSTMENT);
            highPower = Math.max(lowPower + 0.10, highPower - POWER_ADJUSTMENT);
            highPower = Math.min(0.95, highPower);
            setAppliedPower(lowPower);
        }
        phaseStartMs = nowMs;
    }

    private void completeLowToHighTransition(long nowMs, long elapsedMs) {
        if (elapsedMs < SETTLE_TIME_MS) {
            resetCyclePeaks();
            return;
        }

        if (!measurementStarted) {
            measurementStarted = true;
            lastCycleBoundaryMs = nowMs;
            cyclePowerTime = 0.0;
            cycleDuration = 0.0;
            resetCyclePeaks();
            return;
        }

        double period = (nowMs - lastCycleBoundaryMs) / 1000.0;
        double amplitude = (cyclePeakRpm - cycleTroughRpm) / 2.0;
        if (period <= 0.15 || period > 8.0
                || amplitude < MIN_OSCILLATION_AMPLITUDE_RPM
                || cycleDuration <= 0.0) {
            rejectedCycles++;
            if (rejectedCycles > MAX_REJECTED_CYCLES) {
                finishFailure("Oscillation was unstable; no gains saved.");
                return;
            }
        } else {
            amplitudeSum += amplitude;
            periodSum += period;
            averagePowerSum += cyclePowerTime / cycleDuration;
            measuredCycles++;
        }

        lastCycleBoundaryMs = nowMs;
        cyclePowerTime = 0.0;
        cycleDuration = 0.0;
        resetCyclePeaks();

        if (measuredCycles >= CYCLES_TO_MEASURE) {
            finishSuccess();
        }
    }

    private void finishSuccess() {
        double averageAmplitude = amplitudeSum / measuredCycles;
        double averagePeriod = periodSum / measuredCycles;
        double averagePower = averagePowerSum / measuredCycles;
        double relayAmplitude = (highPower - lowPower) / 2.0;

        double ultimateGain = (4.0 * relayAmplitude)
                / (Math.PI * averageAmplitude);
        double tunedKp = 0.6 * ultimateGain;
        double tunedKi = 1.2 * ultimateGain / averagePeriod;
        double tunedKd = 0.075 * ultimateGain * averagePeriod;

        double voltage = readBatteryVoltage();
        double maxTicksPerSec = (voltage / 12.8) * 4600.0;
        double targetTicksPerSec = targetRpm * FlywheelController.TICKS_PER_REV / 60.0;
        double normalizedTarget = targetTicksPerSec / Math.max(maxTicksPerSec, 1.0);
        double tunedKf = averagePower / normalizedTarget;

        if (!Double.isFinite(tunedKp) || !Double.isFinite(tunedKi)
                || !Double.isFinite(tunedKd) || !Double.isFinite(tunedKf)
                || tunedKp <= 0.0 || tunedKi <= 0.0 || tunedKd <= 0.0
                || tunedKf <= 0.0 || tunedKf > MAX_KF) {
            finishFailure("Calculated gains were out of range; no gains saved.");
            return;
        }

        String key = wheelKeys[activeWheel] + ".";
        boolean saved = tuningPreferences.edit()
                .putLong(key + "kP", Double.doubleToLongBits(tunedKp))
                .putLong(key + "kI", Double.doubleToLongBits(tunedKi))
                .putLong(key + "kD", Double.doubleToLongBits(tunedKd))
                .putLong(key + "kF", Double.doubleToLongBits(tunedKf))
                .commit();
        if (!saved) {
            finishFailure("Could not save calculated gains; no gains saved.");
            return;
        }

        results[activeWheel] = String.format(
                java.util.Locale.US,
                "Saved kP %.6f, kI %.6f, kD %.6f, kF %.4f",
                tunedKp, tunedKi, tunedKd, tunedKf);
        motors[activeWheel].setPower(0.0);
        waitForNextWheel();
    }

    private void finishFailure(String reason) {
        motors[activeWheel].setPower(0.0);
        results[activeWheel] = reason;
        waitForNextWheel();
    }

    private void waitForNextWheel() {
        waitingForNextWheel = true;
        nextWheelStartMs = System.currentTimeMillis() + BETWEEN_MOTORS_MS;
    }

    private void setAppliedPower(double power) {
        appliedPower = power;
        motors[activeWheel].setPower(power);
    }

    private void resetCyclePeaks() {
        cyclePeakRpm = 0.0;
        cycleTroughRpm = Double.POSITIVE_INFINITY;
    }

    private double readBatteryVoltage() {
        try {
            if (voltageSensor != null) {
                double voltage = voltageSensor.getVoltage();
                if (Double.isFinite(voltage) && voltage > 1.0) {
                    return voltage;
                }
            }
        } catch (RuntimeException ignored) {
            // Use the documented fallback when a voltage reading is unavailable.
        }
        return 11.0;
    }

    private double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    @Override
    public void stop() {
        if (motors != null) {
            for (DcMotorEx motor : motors) {
                motor.setPower(0.0);
            }
        }
    }
}
