package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.shooting.ClawController;
import org.firstinspires.ftc.teamcode.subsystems.shooting.FlywheelController;
import org.firstinspires.ftc.teamcode.subsystems.shooting.GateController;
import org.firstinspires.ftc.teamcode.subsystems.turret.ImuAlign;

@TeleOp(name = "Teleop", group = "Teleop")
public class Teleop extends OpMode {

    private DcMotor frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive, intakeLeft, intakeRight;
    private DcMotorEx pollenShooter;
    private Servo pollenClaw, nectarClaw, pollenGate, nectarGate;

    private boolean xPressedLast = false;
    private boolean yPressedLast = false;
    private boolean bPressedLast = false;
    private boolean touchpadPressedLast = false;
    private boolean dPadDPressedLast = false;
    private boolean dPadLPressedLast = false;
    private boolean dPadRPressedLast = false;
    private static final double INTAKE_POWER = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.2;
    private static final double SLOW_DRIVE_SCALE = 0.45;
    private static final double NORMAL_DRIVE_SCALE = 1.0;
    private GoBildaPinpointDriver driver;
    private Pose2D position;
    private double heading;
    private double xPos;
    private double yPos;
    private FlywheelController flywheel;
    private ImuAlign imuAlign;
    private GateController gateController;
    private ClawController clawController;

    public void init(){
        // 2 servo gate, 2 servo rotation, 2 servo claw, 4 motor drive, 2 motor intake, 2 motor shooter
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

        intakeLeft.setDirection(DcMotor.Direction.FORWARD);
        intakeRight.setDirection(DcMotor.Direction.FORWARD);

        pollenClaw = hardwareMap.get(Servo.class, "pollenClaw");
        nectarClaw = hardwareMap.get(Servo.class, "nectarClaw");
        pollenGate = hardwareMap.get(Servo.class, "pollenGate");
        nectarGate = hardwareMap.get(Servo.class, "nectarGate");

        driver = hardwareMap.get(GoBildaPinpointDriver.class, "driver");

        imuAlign = new ImuAlign();
        clawController = new ClawController(pollenClaw, nectarClaw);
        VoltageSensor batterySensor = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;
        flywheel = new FlywheelController(pollenShooter, null, telemetry, batterySensor);
        flywheel.setShooterOn(false);
        gateController = new GateController(pollenGate, nectarGate, intakeLeft, intakeRight);
        gateController.setGateClosed(true);
    }

    @Override
    public void start() {
        flywheel.setShooterOn(true);
    }

    public void loop() {
        long nowMs = System.currentTimeMillis();

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        double scale = gamepad1.left_trigger > 0.25
                ? SLOW_DRIVE_SCALE
                : NORMAL_DRIVE_SCALE;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPower = ((y + x + rx) / denominator) * scale;
        double backLeftPower = ((y - x + rx) / denominator) * scale;
        double frontRightPower = ((y - x - rx) / denominator) * scale;
        double backRightPower = ((y + x - rx) / denominator) * scale;

        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);

        boolean touchpadNow = getTouchpad(gamepad1);
        if (touchpadNow && !touchpadPressedLast) {
            flywheel.setModeFar(!flywheel.isUsingFarCoefficients());
        }
        touchpadPressedLast = touchpadNow;

        // HORS flywheel controls: D-pad down toggles; left/right adjust target RPM.
        boolean dPadDNow = gamepad1.dpad_down || gamepad2.dpad_down;
        if (dPadDNow && !dPadDPressedLast) {
            flywheel.toggleShooterOn();
        }
        dPadDPressedLast = dPadDNow;

        boolean dPadLNow = gamepad1.dpad_left || gamepad2.dpad_left;
        if (dPadLNow && !dPadLPressedLast) {
            flywheel.adjustTargetRPM(-50.0);
        }
        dPadLPressedLast = dPadLNow;

        boolean dPadRNow = gamepad1.dpad_right || gamepad2.dpad_right;
        if (dPadRNow && !dPadRPressedLast) {
            flywheel.adjustTargetRPM(50.0);
        }
        dPadRPressedLast = dPadRNow;

        // HORS gate controls: B toggles the gate; Y runs the intake sequence.
        boolean bNow = gamepad1.b || gamepad2.b;
        if (bNow && !bPressedLast && !gateController.isBusy()) {
            gateController.toggleGate();
        }
        bPressedLast = bNow;

        boolean yNow = gamepad1.y || gamepad2.y;
        if (yNow && !yPressedLast && !gateController.isBusy()) {
            gateController.startIntakeSequence(nowMs);
        }
        yPressedLast = yNow;

        if (!gateController.isBusy()) {
            boolean leftTriggerHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD
                    || gamepad2.left_trigger > TRIGGER_THRESHOLD;
            boolean rightTriggerHeld = gamepad1.right_trigger > TRIGGER_THRESHOLD
                    || gamepad2.right_trigger > TRIGGER_THRESHOLD;

            if (leftTriggerHeld) {
                intakeLeft.setPower(-INTAKE_POWER);
                intakeRight.setPower(-INTAKE_POWER);
            } else if (rightTriggerHeld) {
                intakeLeft.setPower(INTAKE_POWER);
                intakeRight.setPower(INTAKE_POWER);
            } else {
                intakeLeft.setPower(0.0);
                intakeRight.setPower(0.0);
            }
        }

        boolean shouldTriggerClaw = gateController.update(nowMs);
        if (shouldTriggerClaw) clawController.trigger(nowMs);

        boolean calibPressed = gamepad1.back || gamepad2.back;
        boolean flywheelTriggerHeld = gamepad1.left_trigger > 0.1
                || gamepad2.left_trigger > 0.1;
        flywheel.handleLeftTrigger(flywheelTriggerHeld);
        flywheel.update(nowMs, calibPressed);

        // Claw is triggered by X, like HORS; the gate sequence can trigger it too.
        boolean xNow = gamepad1.x || gamepad2.x;
        if (xNow && !xPressedLast) clawController.trigger(nowMs);
        xPressedLast = xNow;

        clawController.update(nowMs);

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

        telemetry.addData("Flywheel", flywheel.isShooterOn() ? "ON" : "OFF");
        telemetry.addData("Target RPM", "%.0f", flywheel.getTargetRPM());
        telemetry.addData("Current RPM", "%.0f", flywheel.getCurrentRPM());
        telemetry.addData("Gate", gateController.isBusy() ? "SEQUENCE" :
                gateController.isGateClosed() ? "CLOSED" : "OPEN");
        telemetry.addData("Distance to Target", distanceToTarget);
        telemetry.update();
    }

    private boolean getTouchpad(Gamepad gamepad) {
        try {
            return gamepad.touchpad;
        } catch (Throwable ignored) {
            return gamepad.left_stick_button && gamepad.right_stick_button;
        }
    }

    @Override
    public void stop() {
        flywheel.setShooterOn(false);
        flywheel.update();
        intakeLeft.setPower(0.0);
        intakeRight.setPower(0.0);
    }
}
