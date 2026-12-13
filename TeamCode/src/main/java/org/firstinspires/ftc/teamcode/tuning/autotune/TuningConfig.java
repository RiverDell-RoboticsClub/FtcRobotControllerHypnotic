package org.firstinspires.ftc.teamcode.tuning.autotune;

import com.aaravdhawan25.pidautotuner.ftc.dashboard.AutoTuneDash;

/**
 * Settings for the FtcAutoTune flywheel OpModes (https://ftcautotune.dev/).
 *
 * BEGINNERS: this is the only file you might edit before a tuning run.
 * The target speed below MUST match what TeleOp actually shoots at, or the
 * gains you get are tuned for the wrong speed. Right now TeleOp builds
 * FlywheelPIDF with its default target of 900 ticks/sec for BOTH wheels
 * (see FlywheelPIDF.targetVelocity and Teleop.init), so that is the target
 * here. If you change the shot speed in TeleOp, change it here too.
 *
 * @AutoTuneDash makes every public static field live-editable on the Pulse
 * dashboard that ships with the library, without redeploying code.
 * Values are read when you press START, so edit during INIT, not mid-test.
 */
@AutoTuneDash
public class TuningConfig {

    private TuningConfig() {}

    // ---- What we are tuning ------------------------------------------------

    /** Target flywheel speed, encoder ticks/sec. Matches FlywheelPIDF's
     *  default targetVelocity (900) that TeleOp currently uses for both
     *  pollen and nectar. 900 ticks/sec at 28 ticks/rev is about 1929 RPM. */
    public static double TARGET_TICKS_PER_SEC = 900;

    /** Encoder ticks per flywheel revolution. 28 = goBILDA 6000 RPM motor
     *  encoder with the wheel on the motor shaft (same value the
     *  experimental branch's FlywheelController uses). If the wheel is
     *  geared, multiply by the gear ratio. */
    public static double TICKS_PER_REV = 28;

    // ---- Relay test ----------------------------------------------------------
    // The relay test bangs the motor power forward/reverse around the target
    // and measures how the wheel oscillates. ROBOT ON BLOCKS, NO BALLS LOADED.

    /** Bang-bang power, 0..1. The library suggests 0.5-0.8 for flywheels. */
    public static double RELAY_AMPLITUDE = 0.8;

    /** Oscillation cycles averaged for the result. Library default. */
    public static int CYCLES_TO_COLLECT = 6;

    /** First cycles thrown away while the wheel settles. Library default. */
    public static int CYCLES_TO_IGNORE = 2;

    /** Gives up if the wheel never oscillates, seconds. Library default. */
    public static double RELAY_TEST_TIMEOUT_S = 15.0;

    // ---- Velocity / PIDF -----------------------------------------------------

    /** Relay deadband around the target, in flywheel RPM. Library default. */
    public static double VELOCITY_HYSTERESIS_RPM = 30;

    /** Open-loop powers used to measure feedforward (kF). Library default. */
    public static double[] FEEDFORWARD_TEST_POWERS = {0.5, 0.75, 1.0};

    /** Seconds held at each feedforward power before sampling. Library default. */
    public static double FEEDFORWARD_SETTLE_TIME_S = 1.5;

    /** False = PD-only tuning, kI = 0 (the library's advice for flywheels). */
    public static boolean TUNE_INTEGRAL_TERM = false;
}
