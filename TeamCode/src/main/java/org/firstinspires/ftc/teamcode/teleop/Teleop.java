package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.shooting.FlywheelPIDF;


@Configurable
@TeleOp(name = "Teleop", group = "Teleop")
public class Teleop extends OpMode {

    private DcMotor frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive, intakeLeft, intakeRight;
    private DcMotorEx pollenShooter, nectarShooter;
    private Servo turret, flowerBar, pollenHood, nectarHood;
    private CRServo kicker;
    private final double pollenHoodDown = 0;
    private final double pollenHoodUp = 1;
    private final double nectarHoodDown = 1;
    private final double nectarHoodUp = 0;
    private double pollenKp = 0;
    private double pollenKi = 0;
    private double pollenKd = 0;
    private double pollenKf = 100;
    private double nectarKp = 0;
    private double nectarKi = 0;
    private double nectarKd = 0;
    private double nectarKf = 100;
    private double pollenSavedVelocity = 0;
    private double nectarSavedVelocity = 0;
    private boolean shootersOn = true;
    private boolean xPressedLast = false;
    private boolean yPressedLast = false;
    private boolean aPressedLast = false;
    private boolean dPadUPressedLast, dPadDPressedLast, dPadLPressedLast, dPadRPressedLast = false;
    private boolean dPad1DPressedLast;
    private boolean intakeOn = true;      // replaces the intakePower toggle
    private static final double INTAKE_POWER = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.2;
    private GoBildaPinpointDriver driver;
    private Pose2D position;
    private double heading;
    private double xPos;
    private double yPos;
    private FlywheelPIDF pollenPID;
    private FlywheelPIDF nectarPID;


    public void init(){
        // 4 motor drive, 2 motor intake, 2 motor shooter
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRight");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeft");
        backRightDrive = hardwareMap.get(DcMotor.class, "backRight");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        intakeLeft.setDirection(DcMotor.Direction.FORWARD);
        intakeRight.setDirection(DcMotor.Direction.FORWARD);
        // 1 servo turret, 1 servo kicker, 1 servo flower bar, 2 servo hoods
        turret = hardwareMap.get(Servo.class, "turret");
        kicker = hardwareMap.get(CRServo.class, "kicker");
        flowerBar = hardwareMap.get(Servo.class, "flowerBar");
        pollenHood = hardwareMap.get(Servo.class, "pollenHood");
        nectarHood = hardwareMap.get(Servo.class, "nectarHood");

        driver = hardwareMap.get(GoBildaPinpointDriver.class, "driver");


        pollenPID = new FlywheelPIDF(pollenShooter,pollenKp,pollenKi,pollenKd,pollenKf);
        nectarPID = new FlywheelPIDF(nectarShooter,nectarKp,nectarKi,nectarKd,nectarKf);
        pollenHood.setPosition(pollenHoodDown);
        nectarHood.setPosition(nectarHoodDown);

        pollenSavedVelocity = pollenPID.getTargetVelocity();
        nectarSavedVelocity = nectarPID.getTargetVelocity();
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
            pollenPID.incrementTargetVelocity(100);
        }
        dPadUPressedLast = dPadUNow;
        boolean dPadDNow = gamepad2.dpad_down;
        if (dPadDNow && !dPadDPressedLast) {
            pollenPID.incrementTargetVelocity(-100);
        }
        dPadDPressedLast = dPadDNow;
        boolean dPadLNow = gamepad2.dpad_left;
        if (dPadLNow && !dPadLPressedLast) {
            nectarPID.incrementTargetVelocity(-100);
        }
        dPadLPressedLast = dPadLNow;
        boolean dPadRNow = gamepad2.dpad_right;
        if (dPadRNow && !dPadRPressedLast) {
            nectarPID.incrementTargetVelocity(100);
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

        //shooter
        pollenPID.runPIDByPIDF(pollenShooter,pollenKp,pollenKi,pollenKd,pollenKf);
        nectarPID.runPIDByPIDF(nectarShooter,nectarKp,nectarKi,nectarKd,nectarKf);

        // Shooter ON/OFF toggle using Gamepad 1 D-pad DOWN
        boolean dPad1DNow = gamepad1.dpad_down;
        if (dPad1DNow && !dPad1DPressedLast) {
            shootersOn = !shootersOn;
            if (shootersOn) {
                // Restore saved shooter velocities
                pollenPID.setTargetVelocity(pollenSavedVelocity);
                nectarPID.setTargetVelocity(nectarSavedVelocity);
            } else {
                // Save current velocities before turning off
                pollenSavedVelocity = pollenPID.getTargetVelocity();
                nectarSavedVelocity = nectarPID.getTargetVelocity();
                // Stop both shooters
                pollenPID.setTargetVelocity(0);
                nectarPID.setTargetVelocity(0);
            }
        }
        dPad1DPressedLast = dPad1DNow;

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

        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Distance to Target", distanceToTarget);

        telemetry.addData("Shooters", shootersOn ? "ON" : "OFF");
        telemetry.addData("Pollen Target", pollenPID.getTargetVelocity());
        telemetry.addData("Nectar Target", nectarPID.getTargetVelocity());
        telemetry.update();
    }
}
