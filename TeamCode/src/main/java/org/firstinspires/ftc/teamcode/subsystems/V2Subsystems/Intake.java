package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

public class Intake {
    DcMotor IL, IR;
    public Intake (DcMotor il, DcMotor ir) {
        IL = il;
        IR = ir;
    }

    public void run (double RT, double LT) {
        if (RT > 0) {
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
}
