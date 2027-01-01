package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

public class DriveTrain {
    DcMotor FR, FL, BR, BL;
    public DriveTrain (DcMotor fr, DcMotor fl, DcMotor br, DcMotor bl) {
        FR = fr;
        FL = fl;
        BR = br;
        BL = bl;
    }

    public void move (double x, double y, double w) {
        w -= 0.08*x;
        double D = Math.max(Math.abs(x)+Math.abs(y)+Math.abs(w), 0.8);
        FR.setPower((y-x-w)/D);
        FL.setPower((y+x+w)/D);
        BR.setPower((y+x-w)/D);
        BL.setPower((y-x+w)/D);
    }
}
