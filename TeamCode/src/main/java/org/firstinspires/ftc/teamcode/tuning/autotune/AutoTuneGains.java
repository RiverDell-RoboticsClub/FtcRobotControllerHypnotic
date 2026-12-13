package org.firstinspires.ftc.teamcode.tuning.autotune;

/**
 * Converts FtcAutoTune gains into REV hub PIDF gains.
 *
 * WHY A CONVERSION: FtcAutoTune thinks in "power" units:
 *     power = kP * errorTicksPerSec + kF * targetTicksPerSec   (power is -1..1)
 * The REV hub's built-in velocity PIDF (what FlywheelPIDF sets with
 * setPIDFCoefficients) thinks in "32767 = full power" units. That is why
 * REV's own tuning formula is F = 32767 / maxTicksPerSecond.
 * So every hub gain is just the FtcAutoTune gain multiplied by 32767.
 *
 * BEGINNERS: you do not need to do this math yourself. The AutoTune OpMode
 * prints a ready-to-paste line for TeleOp when the test finishes.
 */
public final class AutoTuneGains {

    /** REV hub output scale: 32767 means full power. */
    public static final double HUB_FULL_POWER = 32767.0;

    private AutoTuneGains() {}

    /** One gain set in REV hub PIDF units (what FlywheelPIDF takes). */
    public static final class HubGains {
        public final double kP;
        public final double kI;
        public final double kD;
        public final double kF;

        HubGains(double kP, double kI, double kD, double kF) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
        }
    }

    /** Convert FtcAutoTune power-unit gains to REV hub PIDF gains. */
    public static HubGains toHubGains(double kP, double kI, double kD, double kF) {
        return new HubGains(kP * HUB_FULL_POWER, kI * HUB_FULL_POWER,
                kD * HUB_FULL_POWER, kF * HUB_FULL_POWER);
    }

    /** Ticks/sec for a flywheel speed in RPM (used for the relay deadband). */
    public static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    /** RPM for a flywheel speed in ticks/sec (telemetry only). */
    public static double ticksPerSecToRpm(double ticksPerSec, double ticksPerRev) {
        return ticksPerSec * 60.0 / ticksPerRev;
    }
}
