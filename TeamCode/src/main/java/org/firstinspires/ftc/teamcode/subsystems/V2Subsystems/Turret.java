package org.firstinspires.ftc.teamcode.subsystems.V2Subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Turret {
    GoBildaPinpointDriver PP;
    Servo TT;
    double P;
    public Turret (GoBildaPinpointDriver pp, Servo tt) {
        PP = pp;
        TT = tt;
        P = 100;
    }

    public String run () {
        PP.update();
        double X = PP.getPosX(DistanceUnit.INCH);
        double Y = PP.getPosY(DistanceUnit.INCH);
        double W = PP.getPosition().getHeading(AngleUnit.DEGREES);
        if (Math.abs(W-P) > 3) {
            TT.setPosition(W / 360 + 0.5);
            P=W;
        }
        return "X: " + Math.round(X) + " Y: " + Math.round(Y) + " W: " + Math.round(W);
    }
}
