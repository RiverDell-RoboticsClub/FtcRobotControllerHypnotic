package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utilities.CurrentLogger;

@TeleOp(name = "MotorTest", group = "Teleop")
public class MotorTest extends OpMode {
    //device names
    private DcMotorEx frontLeft, backLeft, frontRight, backRight, intakeLeft, intakeRight, pollenShooter, nectarShooter;
    private CurrentLogger logger;

    public void init () {
        //drive motors
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        //other motors
        intakeLeft = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        intakeRight = hardwareMap.get(DcMotorEx.class, "intakeRight");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

        intakeLeft.setDirection(DcMotor.Direction.FORWARD);
        intakeRight.setDirection(DcMotor.Direction.REVERSE);
        pollenShooter.setDirection(DcMotor.Direction.FORWARD);
        nectarShooter.setDirection(DcMotor.Direction.FORWARD);

        logger = new CurrentLogger(hardwareMap, "MotorTest");
    }
    public void loop () {
        double FR = 0;
        double FL = 0;
        double BR = 0;
        double BL = 0;
        if (gamepad1.dpad_up) {
            FR = 1;
        } else if (gamepad1.dpad_down) {
            FL = 1;
        } else if (gamepad1.dpad_right) {
            BR = 1;
        } else if (gamepad1.dpad_left) {
            BL = 1;
        }
        if (gamepad1.a) {
            FR=FL=BR=BL=1;
        }
        frontRight.setPower(FR);
        frontLeft.setPower(FL);
        backRight.setPower(BR);
        backLeft.setPower(BL);
        telemetry.addData("FR", frontRight.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("FL", frontLeft.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("BR", backRight.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("BL", backLeft.getCurrent(CurrentUnit.AMPS));
        logger.update();
    }
    public void stop () {
        if (logger != null) {
            logger.close();
        }
    }
}
