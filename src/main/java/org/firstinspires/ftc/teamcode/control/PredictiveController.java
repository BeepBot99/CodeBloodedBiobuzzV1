package org.firstinspires.ftc.teamcode.control;

public class PredictiveController {
    public double kP;
    public double kL;
    public double kQ;

    public PredictiveController(double kP, double kLinear, double kQuadratic) {
        this.kP = kP;
        this.kL = kLinear;
        this.kQ = kQuadratic;
    }

    public double getOutput(double error, double velocity) {
        return kP * (error - velocity * kL - velocity * Math.abs(velocity) * kQ);
    }
}
