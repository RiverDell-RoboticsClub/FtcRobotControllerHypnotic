package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Mecanum Drive Diagnostic", group = "Diagnostics")
public class MecanumDriveDiagnostic extends LinearOpMode {

    private static final double TEST_POWER = 0.20;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        stopAll();

        telemetry.addLine("Hold one button for low-power testing.");
        telemetry.addLine("A=frontLeft B=frontRight X=backLeft Y=backRight");
        telemetry.addLine("Release every button to stop.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            stopAll();

            String running = "none";
            if (gamepad1.a) {
                frontLeft.setPower(TEST_POWER);
                running = "frontLeft";
            } else if (gamepad1.b) {
                frontRight.setPower(TEST_POWER);
                running = "frontRight";
            } else if (gamepad1.x) {
                backLeft.setPower(TEST_POWER);
                running = "backLeft";
            } else if (gamepad1.y) {
                backRight.setPower(TEST_POWER);
                running = "backRight";
            }

            telemetry.addData("Running", running);
            telemetry.addData("Power", TEST_POWER);
            telemetry.addLine("Observe wheel direction and record before setting motor directions.");
            telemetry.update();
        }

        stopAll();
    }

    private void stopAll() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
    }
}
