package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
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
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Context;

import static com.pedropathing.ivy.commands.Commands.infinite;

@Config
public class Drivetrain {
    public static double snapAngle = 15;
    public static double minTranslationalPower = 0.2;
    public static double joystickDeadZone = 0.05;
    public static double translationExponent = 1.5;
    public static double minTurnPower = 0.1; // make two for each axis and volt comp them
    public static double turnExponent = 3;
    public static double relativeDriveOffsetRadians = 0;

    private static Pose transferPose = null;
    public final Follower follower;
    private final TelemetryTable table = Telemetry.table("Drivetrain");
    private final TelemetryTable manualDriveTable = table.table("ManualDrive");

    public final LockController headingLock = new LockController(0.7, Constants.foresightConfig.headingBrakeCoefficients.get().x(), Constants.foresightConfig.headingBrakeCoefficients.get().y(), 0.1, 0.05, true);
    public final LockController xLock = new LockController(0.2, Constants.foresightConfig.linearBrakeCoefficients.get().get(0, 0), Constants.foresightConfig.quadraticBrakeCoefficients.get().get(0, 0), 0.1, 0.05, false);
    public final LockController yLock = new LockController(0.2, Constants.foresightConfig.linearBrakeCoefficients.get().get(1, 1), Constants.foresightConfig.quadraticBrakeCoefficients.get().get(1, 1), 0.1, 0.05, false);

    public Drivetrain(Context context) {
        follower = Constants.create(context.hardwareMap);
        if (transferPose != null) follower.setPose(transferPose);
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

        double scaledTurn = scaleInput(
                turn, minTurnPower, joystickDeadZone, turnExponent
        );

        Vector2D scaledInput = scaleTranslationInput(
                Vector2D.cartesian(forward, -lateral)
        );

        Vector2D robotInput = scaledInput.rotate(
                -heading - relativeDriveOffsetRadians
        );

        Vector2D snappedInput = snapToAxis(robotInput);
        Vector2D fieldInput = snappedInput.rotate(heading);

        double fieldX = xLock.getOutput(
                fieldInput.x(), follower.pose().x(), follower.velocity().vx
        );

        double fieldY = yLock.getOutput(
                fieldInput.y(), follower.pose().y(), follower.velocity().vy
        );

        double turnOutput = headingLock.getOutput(
                scaledTurn, heading, follower.velocity().omega
        );

        Vector2D robotOutput = Vector2D.cartesian(fieldX, fieldY)
                .rotate(-heading);

        follower.manual(robotOutput.x(), robotOutput.y(), turnOutput);

        manualDriveTable.log("Input/X", forward);
        manualDriveTable.log("Input/Y", -lateral);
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

        double scaledMagnitude = scaleInput(
                Math.min(magnitude, 1),
                minTranslationalPower,
                joystickDeadZone,
                translationExponent
        );

        return Vector2D.polar(
                scaledMagnitude,
                input.theta()
        );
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
            follower.update();
            transferPose = pose();

            table.log("X Lock", xLock.getLockedTarget());
            table.log("Y Lock", yLock.getLockedTarget());
            table.log("Heading Lock", headingLock.getLockedTarget());
            table.log("Pose", follower.pose());
            table.log("Pose x", follower.pose().x());
            table.log("Pose y", follower.pose().y());
            table.log("Pose heading (deg)", Math.toDegrees(follower.pose().heading()));
            table.log("Velocity", follower.velocity());
            table.log("Speed", follower.velocity().linSpeed());
        });
    }
}
