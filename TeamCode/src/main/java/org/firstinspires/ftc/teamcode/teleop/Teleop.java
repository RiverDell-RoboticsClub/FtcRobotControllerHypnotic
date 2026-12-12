package org.firstinspires.ftc.teamcode.teleop;

/*
 * Teleop — Hypnotic (4215) driver control.
 *
 * CONTROLS
 *   Gamepad 1 (driver):   left stick = drive/strafe, right stick X = turn
 *                         RIGHT trigger = intake on, LEFT trigger = intake reverse (hold)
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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.shooting.FlywheelController;


@TeleOp(name = "Teleop", group = "Teleop")
public class Teleop extends OpMode {

    private DcMotor frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive, intakeLeft, intakeRight;
    private DcMotorEx pollenShooter, nectarShooter;
    private Servo turret, kicker, flowerBar, pollenHood, nectarHood;
    private final double pollenHoodMin = 0;
    private final double pollenHoodMax = 1;
    private final double nectarHoodMin = 0;
    private final double nectarHoodMax = 1;

    private boolean xPressedLast = false;
    private boolean yPressedLast = false;
    private boolean aPressedLast = false;
    private boolean dPadUPressedLast, dPadDPressedLast, dPadLPressedLast, dPadRPressedLast = false;
    private boolean intakeOn = true;      // replaces the intakePower toggle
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

        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        intakeLeft.setDirection(DcMotor.Direction.FORWARD);
        intakeRight.setDirection(DcMotor.Direction.FORWARD);
        // 1 servo turret, 1 servo kicker, 1 servo flower bar, 2 servo hoods
        turret = hardwareMap.get(Servo.class, "turret");
        kicker = hardwareMap.get(Servo.class, "kicker");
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

        double y = gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPower = (y + x + rx) / denominator;
        double backLeftPower = (y - x + rx) / denominator;
        double frontRightPower = (y - x - rx) / denominator;
        double backRightPower = (y + x - rx) / denominator;

        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);

        boolean yNow = gamepad1.y || gamepad2.y;

        if (yNow && !yPressedLast) {
        }
        yPressedLast = yNow;
        if (gamepad1.right_trigger_pressed) {
            intakeOn = true;
        } else {
            intakeOn = false;
        }

        // REVERSE (only while intake is off and left trigger is held)
        boolean reverseHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD
                || gamepad2.left_trigger > TRIGGER_THRESHOLD;

        double intakePower = INTAKE_POWER;
        if (intakeOn) {
            if (gamepad1.right_trigger_pressed) {
                intakeLeft.setDirection(DcMotor.Direction.REVERSE);
                intakeRight.setDirection(DcMotor.Direction.REVERSE);
                intakePower = INTAKE_POWER;
            }else{
                    intakeLeft.setDirection(DcMotor.Direction.FORWARD);
                    intakeRight.setDirection(DcMotor.Direction.FORWARD);
                    intakePower = INTAKE_POWER;

            }
        }
        else {
            intakePower = 0;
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

        //Shoot sequences

        boolean xNow = gamepad1.x || gamepad2.x;
        if (xNow && !xPressedLast) ;
        xPressedLast = xNow;

        boolean aNow = gamepad1.a || gamepad2.a;
        if (aNow && !aPressedLast ) {

        }
        aPressedLast = aNow;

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
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Distance to Target", distanceToTarget);
        telemetry.update();
    }
}
