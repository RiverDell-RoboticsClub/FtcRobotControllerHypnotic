package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    DcMotorEx PS, NS;
    Servo GT;
    double P,I,D,F,p,i,d, test, open, close;
    boolean EC;
    public Shooter (DcMotorEx ps, DcMotorEx ns, Servo gt) {
        PS = ps;
        NS = ns;
        GT = gt;

        //PIDF constants
        P = 0.0003;
        I = 0.0000001;
        D = 0;
        F = 0.0002;
        EC = false;
        //PIDF values
        p = 0;
        i = 0;
        d = 0;
        test = p;
        //gate positions
        open = 0;
        close = 0.1;
    }

    public String run (double V) {
        //pid background value setup
        double RPM = PS.getVelocity()/28*60;
        double E = V-RPM;
        i += E;
        d = -(E-d);

        //power calculation
        double PWR = P*E+I*i+D*d+F*V;

        //motor whine and reverse loop suppressant
        if (Math.abs(PWR) < 0.1 || p*PWR < 0 || V==0) {
            PWR = 0;
        }
        if (PWR != 0) {
            p = PWR;
        }

        //motor power
        PS.setPower(PWR);
        NS.setPower(PWR);
        EC = Math.abs(E)<0.3;

        //debugger
        return  "\nTarget: " + V +
                "\nRPM: " + Math.round(RPM) +
                "\nError: " + Math.round(E) +
                "\nPWR: " + PWR +
                "\nP: " + P*E +
                "\nI: " + I*i +
                "\nD: " + D*d +
                "\nF: " + F*V +
                "\n";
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
            test = 2150;
        }
    }

    public boolean open (boolean OPEN) {
        if (OPEN) {
            GT.setPosition(open);
        } else {
            GT.setPosition(close);
        }
        return OPEN;
    }
}
