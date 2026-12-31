package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Shooter {
    DcMotorEx PS, NS;
    double P,I,D,p,i,d, test;
    public Shooter (DcMotorEx ps, DcMotorEx ns) {
        PS = ps;
        NS = ns;

        //PIDF
        P = 0.0003;
        I = 0;
        D = 0;
        //values
        p = 0;
        i = 0;
        d = 0;
        test = p;
    }

    public String run (double V) {
        double RPM = PS.getVelocity()/28*60;
        double E = V-RPM;
        i += E;
        d = -(E-d);
        double PWR = P*E+I*i+D*d;
        if (Math.abs(PWR) < 0.1 || p*PWR < 0) {
            PWR = 0;
        }
        if (PWR != 0) {
            p = PWR;
        }
        PS.setPower(PWR);
        NS.setPower(PWR);
        //return (Math.abs(E) < 10);
        return "Target: " + V + " RPM: " + Math.round(RPM) + " Error: " + Math.round(E) + " PWR: " + PWR;
    }

    public double test (boolean up, boolean down) {
        if (up) {
            test += 100;
        } else if (down) {
            test -= 10;
        }
        return test;
    }

    public void stop (boolean left, boolean right) {
        if (left) {
            test = 0;
        } else if (right) {
            test = 4000;
        }
    }
}
