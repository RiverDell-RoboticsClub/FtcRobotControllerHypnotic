package org.firstinspires.ftc.teamcode.subsystems.shooting;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;



// Legacy hub-PIDF wrapper. Teleop no longer uses this (FlywheelController
// replaced it); GateController still takes it as a constructor argument.
public class FlywheelPIDF {
    private DcMotorEx flywheelMotor;
    private double Kp;
    private double Ki;
    private double Kd;
    private double Kf;
    private double curVelocity;
    private double targetVelocity = 900.0;

    public FlywheelPIDF(DcMotorEx flywheel, double Kp, double Ki, double Kd, double Kf){
        this.flywheelMotor=flywheel;
        this.Kp = Kp;
        this.Kd = Kd;
        this.Ki=Ki;
        this.Kf = Kf;
    }
    public void runPID(DcMotorEx flywheelMotor) {
//set new pidf coefficients
            PIDFCoefficients pidfCoefficients = new PIDFCoefficients(Kp,Ki,Kd,Kf); // Ki was hardcoded 0, so the I term never did anything
            flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);

            flywheelMotor.setVelocity(targetVelocity);
            curVelocity = flywheelMotor.getVelocity();

    }
    public void runPIDByPIDF(DcMotorEx flywheelMotor, double Kp, double Ki, double Kd, double Kf) {
//set new pidf coefficients
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(Kp,Ki,Kd,Kf);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);

        flywheelMotor.setVelocity(targetVelocity);
        curVelocity = flywheelMotor.getVelocity();

    }
    public void incrementTargetVelocity(double increment) {
        targetVelocity = targetVelocity + increment;
    }
    public void setTargetVelocity(double Velocity) {
        targetVelocity = Velocity;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }
}
