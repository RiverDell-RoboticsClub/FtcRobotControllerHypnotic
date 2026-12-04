package org.firstinspires.ftc.teamcode.teleop;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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
    private DcMotorEx pollenShooterMotor, nectarShooterMotor;
    private Servo pollenClaw, nectarClaw, pollenGate, nectarGate;

    private boolean xPressedLast = false;
    private boolean yPressedLast = false;
    private boolean bPressedLast = false;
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
    private FlywheelController pollenController;
    private FlywheelController nectarShooter;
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
        pollenShooterMotor = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooterMotor = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        intakeLeft.setDirection(DcMotor.Direction.FORWARD);
        intakeRight.setDirection(DcMotor.Direction.FORWARD);

        pollenClaw = hardwareMap.get(Servo.class, "pollenClaw");
        nectarClaw = hardwareMap.get(Servo.class, "nectarClaw");
        pollenGate = hardwareMap.get(Servo.class, "pollenGate");
        nectarGate = hardwareMap.get(Servo.class, "nectarGate");

        driver = hardwareMap.get(GoBildaPinpointDriver.class, "driver");

        imuAlign = new ImuAlign();
        clawController = new ClawController(pollenClaw, nectarClaw);
        java.util.Iterator<VoltageSensor> voltageSensors = hardwareMap.voltageSensor.iterator();
        VoltageSensor batterySensor = voltageSensors.hasNext() ? voltageSensors.next() : null;
        pollenController = new FlywheelController(pollenShooterMotor, telemetry, batterySensor);
        nectarShooter = new FlywheelController(nectarShooterMotor, telemetry, batterySensor);
        SharedPreferences tuningPreferences = hardwareMap.appContext.getSharedPreferences(
                FlywheelController.TUNING_PREFERENCES,
                Context.MODE_PRIVATE);
        pollenController.loadSavedTuning(tuningPreferences, "pollen");
        nectarShooter.loadSavedTuning(tuningPreferences, "nectar");
        pollenController.setShooterOn(false);
        nectarShooter.setShooterOn(false);
        gateController = new GateController(pollenGate, nectarGate, intakeLeft, intakeRight);
        gateController.setGateClosed(true);
    }

    @Override
    public void start() {
        pollenController.setShooterOn(true);
        nectarShooter.setShooterOn(true);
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

        // Both flywheels use the same fixed PIDF tuning and target controls.
        boolean dPadDNow = gamepad1.dpad_down || gamepad2.dpad_down;
        if (dPadDNow && !dPadDPressedLast) {
            pollenController.toggleShooterOn();
            nectarShooter.toggleShooterOn();
        }
        dPadDPressedLast = dPadDNow;

        boolean dPadLNow = gamepad1.dpad_left || gamepad2.dpad_left;
        if (dPadLNow && !dPadLPressedLast) {
            pollenController.adjustTargetRPM(-50.0);
            nectarShooter.adjustTargetRPM(-50.0);
        }
        dPadLPressedLast = dPadLNow;

        boolean dPadRNow = gamepad1.dpad_right || gamepad2.dpad_right;
        if (dPadRNow && !dPadRPressedLast) {
            pollenController.adjustTargetRPM(50.0);
            nectarShooter.adjustTargetRPM(50.0);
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
        pollenController.handleLeftTrigger(flywheelTriggerHeld);
        nectarShooter.handleLeftTrigger(flywheelTriggerHeld);
        pollenController.update(nowMs, calibPressed);
        nectarShooter.update(nowMs, calibPressed);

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

        telemetry.addData("Pollen Flywheel", pollenController.isShooterOn() ? "ON" : "OFF");
        telemetry.addData("Pollen Target RPM", "%.0f", pollenController.getTargetRPM());
        telemetry.addData("Pollen Current RPM", "%.0f", pollenController.getCurrentRPM());
        telemetry.addData("Nectar Flywheel", nectarShooter.isShooterOn() ? "ON" : "OFF");
        telemetry.addData("Nectar Target RPM", "%.0f", nectarShooter.getTargetRPM());
        telemetry.addData("Nectar Current RPM", "%.0f", nectarShooter.getCurrentRPM());
        telemetry.addData("Gate", gateController.isBusy() ? "SEQUENCE" :
                gateController.isGateClosed() ? "CLOSED" : "OPEN");
        telemetry.addData("Distance to Target", distanceToTarget);
        telemetry.update();
    }

    @Override
    public void stop() {
        pollenController.setShooterOn(false);
        nectarShooter.setShooterOn(false);
        pollenController.update();
        nectarShooter.update();
        intakeLeft.setPower(0.0);
        intakeRight.setPower(0.0);
    }
}
