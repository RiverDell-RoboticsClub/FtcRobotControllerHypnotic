package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Hardware Diagnostic", group = "Diagnostics")
public class HardwareDiagnostic extends LinearOpMode {

    private static final String[] MOTOR_NAMES = {
            "frontLeft", "frontRight", "backLeft", "backRight",
            "intakeLeft", "intakeRight",
            "pollenShooter", "nectarShooter",
            "turret"
    };

    private static final String[] SERVO_NAMES = {
            "pollenClaw", "nectarClaw",
            "pollenGate", "nectarGate",
            "leftHood", "rightHood",
            "turretServo"
    };

    @Override
    public void runOpMode() {
        telemetry.addLine("Read-only diagnostic. No motors or servos are moved.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("MOTORS");
            reportDeviceNames(MOTOR_NAMES, DcMotor.class);

            telemetry.addLine("SERVOS");
            reportDeviceNames(SERVO_NAMES, Servo.class);

            telemetry.addLine("STATUS");
            telemetry.addData("Mode", "Read-only");
            telemetry.addLine("Expected names missing from configuration");
            telemetry.addLine("will appear as NOT FOUND.");
            telemetry.update();
            sleep(250);
        }
    }

    private <T extends HardwareDevice> void reportDeviceNames(String[] names, Class<T> type) {
        for (String name : names) {
            try {
                T device = hardwareMap.get(type, name);

                if (device instanceof DcMotorEx) {
                    DcMotorEx motor = (DcMotorEx) device;
                    telemetry.addData(name, "FOUND | pos=%d", motor.getCurrentPosition());
                } else if (device instanceof DcMotor) {
                    DcMotor motor = (DcMotor) device;
                    telemetry.addData(name, "FOUND | pos=%d", motor.getCurrentPosition());
                } else if (device instanceof Servo) {
                    Servo servo = (Servo) device;
                    telemetry.addData(name, "FOUND | pos=%.3f", servo.getPosition());
                } else {
                    telemetry.addData(name, "FOUND");
                }
            } catch (RuntimeException e) {
                telemetry.addData(name, "NOT FOUND");
            }
        }
    }
}
