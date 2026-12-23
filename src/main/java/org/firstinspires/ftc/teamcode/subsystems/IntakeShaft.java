package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import dev.nextftc.telemetry.TelemetryTable;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.Context;

public class IntakeShaft {
    private final DcMotorEx motor;
    private final double onPower;
    private final double onVelocity;

    private double target = 0;
    private final Mode onMode;
    private Mode mode;

    private final Controller velocityController;
    private final Context context;
    private final TelemetryTable table;

    public IntakeShaft(Context context, DcMotorEx motor, double onPower, double onVelocity, Mode onMode, TelemetryTable table, Controller velocityController) {
        this.motor = motor;
        this.onPower = onPower;
        this.onVelocity = onVelocity;
        this.onMode = onMode;
        this.mode = onMode;
        this.table = table;
        this.context = context;
        this.velocityController = velocityController;

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void set(Mode mode, double target) {
        this.target = target;
        this.mode = mode;
    }

    public void setVelocity(double velocity) {
        set(Mode.VELOCITY, velocity);
    }

    public void setPower(double power) {
        set(Mode.POWER, power);
    }

    public void on() {
        set(onMode, onMode == Mode.POWER ? onPower : onVelocity);
    }

    public void off() {
        setPower(0);
    }

    public void reverse() {
        setPower(-1);
    }

    public double getCurrent() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    public void periodic(boolean logCurrent) {
        double output = 0;

        switch (mode) {
            case POWER:
                output = target;
                velocityController.reset();
                break;

            case VELOCITY:
                double velocity = motor.getVelocity();
                double error = target - velocity;
                double desiredVoltage = velocityController.calculate(
                        target, error
                );
                output = desiredVoltage / context.getVoltage();

                table.log("DesiredVoltage", desiredVoltage);
                table.log("TargetVelocity", target);
                table.log("Error", error);
                table.log("Velocity", velocity);
                break;
        }

        motor.setPower(output);

        table.log("Power", motor.getPower());
        table.log("Mode", mode.toString());

        if (logCurrent) {
            table.log("Current", getCurrent());
        }
    }

    public enum Mode {
        POWER, VELOCITY
    }
}