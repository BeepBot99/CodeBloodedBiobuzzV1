package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;
import org.firstinspires.ftc.teamcode.control.LockController;
import org.firstinspires.ftc.teamcode.control.PredictiveController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Context;
import dev.nullftc.profiler.Profiler;

import java.util.function.Supplier;

import static com.pedropathing.ivy.commands.Commands.infinite;

@Config
public class Drivetrain {
    public static double snapAngle = 15;
    public static double minForwardVoltage = 1.3;
    public static double minLateralVoltage = 3.0;
    public static double minTurnVoltage = 1.3;
    public static double joystickDeadZone = 0.05;
    public static double translationExponent = 1.5;
    public static double turnExponent = 3;
    public static double relativeDriveOffsetRadians = 0;
    public static double headingP = 0;
    public static double headingD = 0;
    public static double headingS = 0;
    public static double headingDeadZone = 1;
    public static boolean usePredictiveHeading = false;

    private static Pose transferPose = null;
    public final Follower follower;
    private final Context context;
    private final TelemetryTable table = Telemetry.table("Drivetrain");
    private final TelemetryTable manualDriveTable = table.table("ManualDrive");

    public static final PredictiveController.Coefficients headingLockCoefficients = new PredictiveController.Coefficients(0, Constants.foresightConfig.headingBrakeCoefficients.get().x(), Constants.foresightConfig.headingBrakeCoefficients.get().y(), true);
    public static final PredictiveController.Coefficients xLockCoefficients = new PredictiveController.Coefficients(0, Constants.foresightConfig.linearBrakeCoefficients.get().get(0, 0), Constants.foresightConfig.quadraticBrakeCoefficients.get().get(0, 0), false);
    public static final PredictiveController.Coefficients yLockCoefficients = new PredictiveController.Coefficients(0, Constants.foresightConfig.linearBrakeCoefficients.get().get(1, 1), Constants.foresightConfig.quadraticBrakeCoefficients.get().get(1, 1), false);

    private final LockController headingLock;
    private final LockController xLock;
    private final LockController yLock;

    private final Profiler profiler;

    public Drivetrain(Context context) {
        follower = Constants.create(context.hardwareMap);
        if (transferPose != null) follower.setPose(transferPose);
        this.context = context;
        profiler = context.profiler;

        Controller xController = new PredictiveController(() -> xLockCoefficients);
        Controller yController = new PredictiveController(() -> yLockCoefficients);
        Controller headingController;

        if (usePredictiveHeading) {
            headingController = new PredictiveController(() -> headingLockCoefficients);
        }
        else {
            headingController = Controller.sum(
                    Controller.proportional(() -> headingP),
                    Controller.derivative(() -> headingD),
                    staticDeadZoneFeedforward(() -> headingS, () -> headingDeadZone)
            );
        }

        headingLock = new LockController(headingController, joystickDeadZone, 0.5);
        xLock = new LockController(xController, joystickDeadZone, 0.05);
        yLock = new LockController(yController, joystickDeadZone, 0.05);
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
        follower.update();
        headingLock.reset();
        xLock.reset();
        yLock.reset();
    }

    public static void setTransferPose(Pose pose) {
        transferPose = pose;
    }

    public void drive(double forward, double lateral, double turn) {
        double heading = follower.pose().heading();
        double voltage = context.getVoltage();

        Vector2D robotInput = Vector2D.cartesian(forward, lateral)
                .rotate(-heading - relativeDriveOffsetRadians);

        Vector2D snappedInput = snapToAxis(robotInput);

        Vector2D scaledInput = scaleTranslationInput(snappedInput);

        Vector2D fieldInput = snappedInput.rotate(heading);
        Vector2D scaledFieldInput = scaledInput.rotate(heading);

        double scaledTurn = scaleInput(
                turn,
                minTurnVoltage / voltage,
                joystickDeadZone,
                turnExponent
        );

        double fieldX = xLock.getOutput(
                fieldInput.x(),
                scaledFieldInput.x(),
                follower.pose().x(),
                follower.velocity().vx
        );

        double fieldY = yLock.getOutput(
                fieldInput.y(),
                scaledFieldInput.y(),
                follower.pose().y(),
                follower.velocity().vy
        );

        double turnOutput = headingLock.getOutput(
                turn,
                scaledTurn,
                heading,
                follower.velocity().omega
        );

        Vector2D robotOutput = Vector2D.cartesian(fieldX, fieldY)
                .rotate(-heading);

        follower.manual(robotOutput.x(), robotOutput.y(), turnOutput);

        manualDriveTable.log("Input/X", forward);
        manualDriveTable.log("Input/Y", lateral);
        manualDriveTable.log("Input/Turn", turn);

        manualDriveTable.log("Scaled/X", scaledInput.x());
        manualDriveTable.log("Scaled/Y", scaledInput.y());
        manualDriveTable.log("Scaled/Turn", scaledTurn);

        manualDriveTable.log("Output/Field/X", fieldX);
        manualDriveTable.log("Output/Field/Y", fieldY);

        manualDriveTable.log("Output/Robot/X", robotOutput.x());
        manualDriveTable.log("Output/Robot/Y", robotOutput.y());
        manualDriveTable.log("Output/Turn", turnOutput);
    }

    public static Controller staticDeadZoneFeedforward(double kS, double deadZone) {
        return (target, error) -> Math.abs(error) > deadZone ? kS * Math.signum(error) : 0;
    }

    public static Controller staticDeadZoneFeedforward(Supplier<Double> kS, Supplier<Double> deadZone) {
        return (target, error) -> Math.abs(error) > deadZone.get() ? kS.get() * Math.signum(error) : 0;
    }

    private static double scaleInput(double input, double minPower, double deadZone, double exponent) {
        if (Math.abs(input) <= deadZone) {
            return 0;
        }

        double normalizedInput = (Math.abs(input) - deadZone) / (1 - deadZone);

        return Math.signum(input) * (
                minPower + (1 - minPower) * Math.pow(normalizedInput, exponent)
        );
    }

    private Vector2D scaleTranslationInput(Vector2D input) {
        double magnitude = input.magnitude();

        if (magnitude <= joystickDeadZone) {
            return Vector2D.cartesian(0, 0);
        }

        double angle = input.theta();

        double minVoltage = Math.hypot(
                minForwardVoltage * Math.cos(angle),
                minLateralVoltage * Math.sin(angle)
        );

        double scaledMagnitude = scaleInput(
                Math.min(magnitude, 1),
                minVoltage / context.getVoltage(),
                joystickDeadZone,
                translationExponent
        );

        return Vector2D.polar(scaledMagnitude, angle);
    }

    private Vector2D snapToAxis(Vector2D vector) {
        double angle = vector.theta();
        double nearestAxis = Math.rint(angle / (Math.PI / 2)) * (Math.PI / 2);

        if (Math.abs(angle - nearestAxis) < Math.toRadians(snapAngle)) {
            return Vector2D.polar(vector.magnitude(), nearestAxis);
        }

        return vector;
    }

    public Pose pose() {
        return follower.pose();
    }

    public Velocity velocity() {
        return follower.velocity();
    }

    public Command follow(Path path) {
        return PedroCommands.follow(follower, path);
    }

    public Command periodic() {
        return infinite(() -> {
            profiler.start("Drivetrain Periodic");
            profiler.start("Follower Update");
            follower.update();
            profiler.end("Follower Update");
            transferPose = pose();

            profiler.start("Drivetrain Telemetry");
            table.log("X Target", xLock.getLockedTarget());
            table.log("Y Target", yLock.getLockedTarget());
            table.log("Heading Target", headingLock.getLockedTarget());
            table.log("Pose", follower.pose());
            table.log("Pose x", follower.pose().x());
            table.log("Pose y", follower.pose().y());
            table.log("Pose heading (deg)", Math.toDegrees(follower.pose().heading()));
            table.log("Velocity", follower.velocity());
            table.log("Heading Velocity", follower.velocity().omega);
            table.log("Heading Error", headingLock.getError());
            table.log("Heading Locking?", headingLock.isLocking());
            table.log("Speed", follower.velocity().linSpeed());
            profiler.end("Drivetrain Telemetry");
            profiler.end("Drivetrain Periodic");
        });
    }
}
