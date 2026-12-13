package org.firstinspires.ftc.teamcode.teleop;

/*
 * Teleop — Hypnotic (4215) driver control.
 *
 * CONTROLS
 *   Gamepad 1 (driver):   left stick = drive/strafe, right stick X = turn
 *                         HOLD RIGHT trigger = intake in, HOLD LEFT trigger = eject
 *                         (both triggers at once = intake stopped)
 *   Gamepad 2 (operator): HOLD Y = spin pollen flywheel, HOLD X = spin nectar flywheel
 *                         (release the button and that wheel stops)
 *                         dpad up/down = pollen target +/- 50 RPM
 *                         dpad right/left = nectar target +/- 50 RPM
 *
 * FLYWHEELS: each wheel is run by a FlywheelController (custom PIDF loop from
 * MAINHORS26, in subsystems/shooting) instead of the hub setVelocity() the old
 * FlywheelPIDF wrapper used. CHANGE SHOT SPEED HERE: pollenTargetRpm /
 * nectarTargetRpm below (keep closeRPM/farRPM in FlywheelController matching,
 * AutoTune reads those), or nudge live with the dpad. Tune gains in
 * FlywheelController — or run the AutoTune OpModes (group "Tuning") first and
 * paste the gains they print. There is no gate servo in this TeleOp, so watch
 * the "At Speed" telemetry before feeding a shot.
 */

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.shooting.FlywheelController;


@Configurable
@TeleOp(name = "Teleop", group = "Teleop")
public class Teleop extends OpMode {

    private DcMotor frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive, intakeLeft, intakeRight;
    private DcMotorEx pollenShooter, nectarShooter;
    private Servo turret, flowerBar, pollenHood, nectarHood;
    private CRServo kicker; // continuous-rotation servo, not a position servo
    // Hoods are parked at their min position in init() and never moved in
    // loop() yet. If you add hood control, clamp positions to [0, 1].
    private final double pollenHoodMin = 0;
    private final double nectarHoodMin = 1; // nectar hood mounted flipped: down = 1

    private boolean dPadUPressedLast, dPadDPressedLast, dPadLPressedLast, dPadRPressedLast = false;
    private static final double INTAKE_POWER = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.2;
    private GoBildaPinpointDriver driver;
    private Pose2D position;
    private double heading;
    private double xPos;
    private double yPos;
    private FlywheelController pollenController;
    private FlywheelController nectarController;

    // Flywheel target speeds in RPM. Old code ran both wheels at 900 ticks/sec
    // (~1929 RPM at 28 ticks/rev); targets sit either side of that so each
    // wheel keeps its own gain set (see RPM_SWITCH_THRESHOLD in FlywheelController).
    private double pollenTargetRpm = 1900;
    private double nectarTargetRpm = 1950;
    private long lastLoopMs = 0; // for loop-time telemetry


    public void init(){
        // 4 motor drive, 2 motor intake, 2 motor shooter
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotor.class, "backRight");

        // Drive directions: left side FORWARD, right side REVERSE. The left
        // and right motors are mounted mirrored, so opposite directions make
        // positive power drive BOTH sides forward. If the robot drives
        // backward when you push the stick forward, flip all four of these.
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        // Intake directions: set ONCE here in init(), opposite each other.
        // The two intake motors are mounted mirrored, so they need opposite
        // directions or the rollers fight each other. With this setup,
        // POSITIVE power = intake in, NEGATIVE power = eject (see loop()).
        // If positive power ejects instead of intaking, flip BOTH lines.
        intakeLeft.setDirection(DcMotor.Direction.FORWARD);
        intakeRight.setDirection(DcMotor.Direction.REVERSE);
        // 1 servo turret, 1 servo kicker, 1 servo flower bar, 2 servo hoods
        turret = hardwareMap.get(Servo.class, "turret");
        kicker = hardwareMap.get(CRServo.class, "kicker");
        flowerBar = hardwareMap.get(Servo.class, "flowerBar");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        driver = hardwareMap.get(GoBildaPinpointDriver.class, "driver");


        // One controller per wheel + battery voltage for feedforward compensation.
        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();
        pollenController = new FlywheelController(pollenShooter, telemetry, voltageSensor);
        nectarController = new FlywheelController(nectarShooter, telemetry, voltageSensor);
        pollenController.setTargetRpm(0); // wheels stay stopped until Y/X held
        nectarController.setTargetRpm(0);
        pollenHood.setPosition(pollenHoodMin);
        nectarHood.setPosition(nectarHoodMin);
    }


    public void loop() {
        long nowMs = System.currentTimeMillis();

        // Gamepad sticks report -1 when pushed UP/forward, so negate Y to
        // make "push forward" mean positive (forward) power. Without the
        // minus sign the robot drives backward. Small deadband stops the
        // robot creeping when the sticks are resting slightly off-center.
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        if (Math.abs(y) < 0.05) y = 0;
        if (Math.abs(x) < 0.05) x = 0;
        if (Math.abs(rx) < 0.05) rx = 0;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPower = (y + x + rx) / denominator;
        double backLeftPower = (y - x + rx) / denominator;
        double frontRightPower = (y - x - rx) / denominator;
        double backRightPower = (y + x - rx) / denominator;

        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);

        // Intake: hold RIGHT trigger to intake in, hold LEFT trigger to
        // eject, release both to stop. Pressing both at once also stops
        // (they cancel out). Directions were set once in init() — here we
        // only change the power sign, never the direction.
        boolean intakeIn = gamepad1.right_trigger > TRIGGER_THRESHOLD
                || gamepad2.right_trigger > TRIGGER_THRESHOLD;
        boolean intakeOut = gamepad1.left_trigger > TRIGGER_THRESHOLD
                || gamepad2.left_trigger > TRIGGER_THRESHOLD;
        double intakePower = 0;
        if (intakeIn && !intakeOut) {
            intakePower = INTAKE_POWER;   // positive = intake in
        } else if (intakeOut && !intakeIn) {
            intakePower = -INTAKE_POWER;  // negative = eject
        }
        intakeLeft.setPower(intakePower);
        intakeRight.setPower(intakePower);

        //Set target Velocity
        boolean dPadUNow = gamepad2.dpad_up;
        if (dPadUNow && !dPadUPressedLast) {
            pollenTargetRpm += 50; // was +100 ticks/sec in old code
        }
        dPadUPressedLast = dPadUNow;
        boolean dPadDNow = gamepad2.dpad_down;
        if (dPadDNow && !dPadDPressedLast) {
            pollenTargetRpm = Math.max(0, pollenTargetRpm - 50);
        }
        dPadDPressedLast = dPadDNow;
        boolean dPadLNow = gamepad2.dpad_left;
        if (dPadLNow && !dPadLPressedLast) {
            nectarTargetRpm = Math.max(0, nectarTargetRpm - 50);
        }
        dPadLPressedLast = dPadLNow;
        boolean dPadRNow = gamepad2.dpad_right;
        if (dPadRNow && !dPadRPressedLast) {
            nectarTargetRpm += 50; // was +100 ticks/sec in old code
        }
        dPadRPressedLast = dPadRNow;

        // Shooters: hold Y (pollen) / X (nectar) on gamepad2 to spin up,
        // release to stop. Controllers run every loop either way so the
        // wheel is actively held at target (or at 0) — never left coasting
        // on a stale power.
        boolean spinPollen = gamepad2.y;
        boolean spinNectar = gamepad2.x;
        pollenController.setTargetRpm(spinPollen ? pollenTargetRpm : 0);
        nectarController.setTargetRpm(spinNectar ? nectarTargetRpm : 0);
        pollenController.update();
        nectarController.update();

        // Odometry Code
        driver.update();
        position = driver.getPosition();
        heading = position.getHeading(AngleUnit.DEGREES);
        xPos = position.getX(DistanceUnit.INCH);
        yPos = position.getY(DistanceUnit.INCH);

        // Experimental Code

        // Define goal's position
        double targetX = 10;
        double targetY = 138;

        // Calculate x/y offsets from goal
        double xOffset = targetX - xPos;
        double yOffset = targetY - yPos;

        // Determine distance to goal
        double distanceToTarget = Math.hypot(xOffset, yOffset);

        // Loop time: healthy is under ~20 ms (50+ Hz). If it climbs, the
        // flywheel loop gets sloppy — check for slow code added to loop().
        long loopMs = nowMs - lastLoopMs;
        lastLoopMs = nowMs;
        telemetry.addData("Loop Time", "%d ms (%.0f Hz)", loopMs, loopMs > 0 ? 1000.0 / loopMs : 0);
        telemetry.addData("Pollen Target RPM", "%.0f", pollenController.getTargetRpm());
        telemetry.addData("Pollen Current RPM", "%.0f", pollenController.getCurrentRPM());
        telemetry.addData("Pollen At Speed", spinPollen && pollenController.isAtSpeed());
        telemetry.addData("Nectar Target RPM", "%.0f", nectarController.getTargetRpm());
        telemetry.addData("Nectar Current RPM", "%.0f", nectarController.getCurrentRPM());
        telemetry.addData("Nectar At Speed", spinNectar && nectarController.isAtSpeed());
        telemetry.addData("Intake", intakePower > 0 ? "IN" : intakePower < 0 ? "EJECT" : "OFF");
        telemetry.addData("Distance to Target", distanceToTarget);

        telemetry.update();
    }
}
