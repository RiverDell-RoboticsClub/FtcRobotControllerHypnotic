package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.V2Subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.V2Subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.V2Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.V2Subsystems.Turret;
import org.firstinspires.ftc.teamcode.utilities.CurrentLogger;

@TeleOp(name = "TeleopV2", group = "Teleop")
@SuppressWarnings("FieldCanBeLocal")
public class TeleopV2 extends OpMode {
    //device names
        private DcMotor frontLeft, backLeft, frontRight, backRight, intakeLeft, intakeRight;
        private DcMotorEx pollenShooter, nectarShooter;
        private Servo turret, flowerBar, pollenHood, pollenGate;
        private GoBildaPinpointDriver pinpoint;
    //subsystems
        private DriveTrain DT;
        private Intake IT;
        private Shooter SR;
        private Turret TT;
    //logging
        private CurrentLogger logger;

    public void init () {
        //drive motors
            frontRight = hardwareMap.get(DcMotor.class, "frontRight");
            frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
            backRight = hardwareMap.get(DcMotor.class, "backRight");
            backLeft = hardwareMap.get(DcMotor.class, "backLeft");

            frontRight.setDirection(DcMotor.Direction.FORWARD);
            frontLeft.setDirection(DcMotor.Direction.REVERSE);
            backRight.setDirection(DcMotor.Direction.FORWARD);
            backLeft.setDirection(DcMotor.Direction.REVERSE);
        //other motors
            intakeLeft = hardwareMap.get(DcMotor.class, "intakeLeft");
            intakeRight = hardwareMap.get(DcMotor.class, "intakeRight");
            pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
            nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");

            intakeLeft.setDirection(DcMotor.Direction.FORWARD);
            intakeRight.setDirection(DcMotor.Direction.REVERSE);
            pollenShooter.setDirection(DcMotor.Direction.FORWARD);
            nectarShooter.setDirection(DcMotor.Direction.FORWARD);
        //servos
            turret = hardwareMap.get(Servo.class, "turret");
            flowerBar = hardwareMap.get(Servo.class, "flowerBar");
            pollenHood = hardwareMap.get(Servo.class, "pollenHood");
            pollenGate = hardwareMap.get(Servo.class, "pollenGate");
        //pinpoint
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

            pinpoint.setOffsets(75, -120, DistanceUnit.MM);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
            pinpoint.resetPosAndIMU();
            pinpoint.setPosX(0, DistanceUnit.INCH);
            pinpoint.setPosY(144, DistanceUnit.INCH);
        //subsystems
            DT = new DriveTrain(frontRight, frontLeft, backRight, backLeft);
            IT = new Intake(intakeLeft, intakeRight);
            SR = new Shooter(pollenShooter, nectarShooter);
            TT = new Turret(pinpoint, turret);
        //logging
            logger = new CurrentLogger(hardwareMap, "TeleopV2");
    }
    public void loop () {
        //driver input
        DT.move(gamepad1.left_stick_x*1.1, -gamepad1.left_stick_y, gamepad1.right_stick_x*0.5);
        IT.run(gamepad1.right_trigger, gamepad1.left_trigger);
        //automatic
        telemetry.addData("pos", TT.run());

        telemetry.addData("flywheel",SR.run(SR.test(gamepad1.dpad_up, gamepad1.dpad_down)));
        SR.stop (gamepad1.dpad_left, gamepad1.dpad_right);
        logger.update();
    }
    public void stop () {
        if (logger != null) {
            logger.close();
        }
    }
}
