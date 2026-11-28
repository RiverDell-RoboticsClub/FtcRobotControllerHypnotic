package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.qualcomm.robotcore.hardware.DcMotor;

public class DriveController {
    private static final double STICK_DEADBAND = 0.05;

    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;

    public DriveController(
            DcMotor frontLeft,
            DcMotor frontRight,
            DcMotor backLeft,
            DcMotor backRight) {
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.backLeft = backLeft;
        this.backRight = backRight;
    }

    public void setDrive(double axial, double lateral, double yaw, double scale) {
        axial = applyDeadband(axial);
        lateral = applyDeadband(lateral);
        yaw = applyDeadband(yaw);

        scale = clip(scale, 0.0, 1.0);

        double frontLeftPower = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower = axial - lateral + yaw;
        double backRightPower = axial + lateral - yaw;

        double largest = 1.0;
        largest = Math.max(largest, Math.abs(frontLeftPower));
        largest = Math.max(largest, Math.abs(frontRightPower));
        largest = Math.max(largest, Math.abs(backLeftPower));
        largest = Math.max(largest, Math.abs(backRightPower));

        frontLeftPower = frontLeftPower / largest * scale;
        frontRightPower = frontRightPower / largest * scale;
        backLeftPower = backLeftPower / largest * scale;
        backRightPower = backRightPower / largest * scale;

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }

    public void stop() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
    }

    private double applyDeadband(double value) {
        if (Math.abs(value) <= STICK_DEADBAND) {
            return 0.0;
        }

        double magnitude = (Math.abs(value) - STICK_DEADBAND)
                / (1.0 - STICK_DEADBAND);
        return Math.copySign(Math.min(magnitude, 1.0), value);
    }

    private double clip(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
