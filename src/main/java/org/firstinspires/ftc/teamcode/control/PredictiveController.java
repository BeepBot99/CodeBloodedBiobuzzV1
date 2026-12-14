package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.control.LockController.angleWrap;

public class PredictiveController {
    public double kP;
    public double kL;
    public double kQ;

    public PredictiveController(double kP, double kLinear, double kQuadratic) {
        this.kP = kP;
        this.kL = kLinear;
        this.kQ = kQuadratic;
    }

    public double getOutput(double error, double velocity, boolean angular) {
        double predictedError = error
                - velocity * kL
                - velocity * Math.abs(velocity) * kQ;

        if (angular) {
            predictedError = angleWrap(predictedError);
        }

        return kP * predictedError;
    }
}
