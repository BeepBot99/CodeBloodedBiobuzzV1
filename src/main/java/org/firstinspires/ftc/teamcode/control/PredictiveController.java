package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.controllers.Controller;
import com.pedropathing.utils.Angle;

import java.util.function.Supplier;

public final class PredictiveController implements Controller {

    public static class Coefficients {
        public double kP;
        public double kL;
        public double kQ;
        public boolean angular;

        public Coefficients(double kP, double kL, double kQ, boolean angular) {
            this.kP = kP;
            this.kL = kL;
            this.kQ = kQ;
            this.angular = angular;
        }

        public Coefficients() {
            this(0, 0, 0, false);
        }
    }

    private final Supplier<Coefficients> coefficients;

    public PredictiveController(Supplier<Coefficients> coefficients) {
        this.coefficients = coefficients;
    }

    @Override
    public double calculate(double target, double error) {
        throw new RuntimeException("Cannot use predictive controller without velocity. Use .calculate(double target, double error, double velocity) instead.");
    }

    @Override
    public double calculate(double target, double error, double velocity) {
        Coefficients c = coefficients.get();

        if (c.angular) {
            error = Angle.normalizeSigned(error);
        }

        double predictedError = error
                - velocity * c.kL
                - velocity * Math.abs(velocity) * c.kQ;

        if (c.angular) {
            predictedError = Angle.normalizeSigned(predictedError);
        }

        return c.kP * predictedError;
    }
}