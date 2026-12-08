package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.controllers.Controller;
import java.util.function.Supplier;

public final class VelocityController implements Controller {

    public static class Coefficients {
        public double kP;
        public double kV;
        public double kS;

        public Coefficients(double kP, double kV, double kS) {
            this.kP = kP;
            this.kV = kV;
            this.kS = kS;
        }

        public Coefficients() {
            this(0,0,0);
        }
    }

    private final Controller controller;

    public VelocityController(Supplier<Coefficients> coefficients) {
        controller = Controller.sum(
                Controller.proportional(() -> coefficients.get().kP),
                Controller.proportionalFeedforward(() -> coefficients.get().kV),
                Controller.staticTargetFeedforward(() -> coefficients.get().kS)
        );
    }

    @Override
    public double calculate(double target, double error) {
        return controller.calculate(target, error);
    }

    @Override
    public void reset() {
        controller.reset();
    }
}