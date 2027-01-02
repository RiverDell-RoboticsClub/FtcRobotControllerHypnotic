package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Turret {
    GoBildaPinpointDriver PP;
    Servo TT, HD;
    double P, TX, TY;
    public Turret (GoBildaPinpointDriver pp, Servo tt, Servo hd) {
        PP = pp;
        TT = tt;
        HD = hd;
        P = 100;
        TY = 72;
    }

    public String run () {
        PP.update();
        //pinpoint values
        double X = PP.getPosX(DistanceUnit.INCH);
        double Y = PP.getPosY(DistanceUnit.INCH);
        double W = PP.getPosition().getHeading(AngleUnit.DEGREES);
        double VX = PP.getVelX(DistanceUnit.INCH);
        double VY = PP.getVelY(DistanceUnit.INCH);
        double VW = PP.getHeadingVelocity(AngleUnit.DEGREES.getUnnormalized());

        //field side
        if (X>72) {
            TX = 96;
        } else {
            TX = 48;
        }

        //goal dist
        double DX = X-TX+VX/8;
        double DY = Y-TY+VY/8;
        double DW = Math.toDegrees(Math.atan2(DY,-DX));

        //normalization + deadband
        double AW = W + VW/8 + DW;
        if (Math.abs(AW-P) > 3) {
            TT.setPosition(normalize(AW));
            P=AW;
        }

        //debugger
        return  "\nX: " + Math.round(X) +
                "\nY: " + Math.round(Y) +
                "\nW: " + Math.round(W) +
                "\nAW: " + Math.round(AW) +
                "\nVX: " + Math.round(VX) +
                "\nVY: " + Math.round(VY) +
                "\nVW: " + Math.round(VW) +
                "\nDW: " + Math.round(DW) +
                "\n";
    }

    private double normalize (double input) {
        input/= 360;
        input += 0.5;
        if (input > 1) {
            input -= 1;
        }
        return input;
    }
}
