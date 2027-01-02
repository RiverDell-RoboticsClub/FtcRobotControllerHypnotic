package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    DcMotor IL, IR;
    Servo FB;
    double up, down;
    public Intake (DcMotor il, DcMotor ir, Servo fb) {
        IL = il;
        IR = ir;
        FB = fb;
        up = 0;
        down = 1;
    }

    public void run (double RT, double LT, boolean gate, boolean bar) {
        if (RT > 0 || gate || bar) {
            in();
        } else if (LT > 0) {
            out();
        } else {
            stop();
        }
    }

    private void in () {
        IL.setPower(1);
        IR.setPower(1);
    }

    private void out () {
        IL.setPower(-1);
        IR.setPower(-1);
    }

    private void stop () {
        IL.setPower(0);
        IR.setPower(0);
    }

    public boolean bar (boolean DOWN) {
        if (DOWN) {
            FB.setPosition(down);
        } else {
            FB.setPosition(up);
        }
        return DOWN;
    }
}
