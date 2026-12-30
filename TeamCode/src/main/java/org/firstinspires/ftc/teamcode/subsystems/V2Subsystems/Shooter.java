package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Shooter {
    DcMotorEx PS, NS;
    double P,I,D,F,i,d, test;
    public Shooter (DcMotorEx ps, DcMotorEx ns) {
        PS = ps;
        NS = ns;

        //PIDF
        P = 0.1;
        I = 0.001;
        D = 0.01;
        F = 0.1;
        //values
        i = 0;
        d = 0;
        test = 0;
    }

    public boolean run (double V) {
        double RPM = PS.getVelocity()/28*60;
        double E = V-RPM;
        i += E;
        d = -(E-d);
        double PWR = P*E+I*i+D*d;

        PS.setPower(PWR);
        NS.setPower(PWR);
        return Math.abs(E) < 10;
    }

    public double test (boolean up, boolean down) {
        if (up) {
            test += 10;
        } else if (down) {
            test -= 10;
        }
        return test;
    }
}
