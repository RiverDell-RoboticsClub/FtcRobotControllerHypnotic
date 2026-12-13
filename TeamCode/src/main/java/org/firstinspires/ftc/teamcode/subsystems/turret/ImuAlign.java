package org.firstinspires.ftc.teamcode.subsystems.turret;

public class ImuAlign {
    private double yShoot;
    private double xShoot;
    private double angleShoot;
    private double distanceToTarget;
    private static double distanceToRPMConstant = 100;
    public void update(double xPos, double yPos, double angle, boolean blue){
        if (yPos>72){
            yShoot = 60;
        }
        else{
            yShoot = 144-60;
        }
        if (blue){
            xShoot = 144-60;
        }
        else{
            xShoot = 60;
        }
        double xOffset = xPos-xShoot;
        double yOffset = yPos-yShoot;
        // Signed offsets (not Math.abs) so the angle knows left vs right.
        angleShoot=Math.atan2(xOffset,yOffset);
        distanceToTarget = Math.hypot(xOffset, yOffset);
    }
    public double target(){
        return distanceToTarget*distanceToRPMConstant;
    }
    public double getTurretAngle(){
        // 93.0/130.0, not 93/130: integer division made this always 0.
        return angleShoot*(93.0/130.0);
    }
}

/*
        // Define goal's position
        double targetX = 10;
        double targetY = 138;

        // Calculate x/y offsets from goal
        double xOffset = targetX - xPos;
        double yOffset = targetY - yPos;

        // Determine distance to goal
        double distanceToTarget = Math.hypot(xOffset, yOffset);
       */
