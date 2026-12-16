package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.controllers.Controller;

public class LockController {
    private double lockedTarget = 0;
    private boolean decelerating = true;
    private boolean hasInput = false;
    private double error = 0;

    private final double lockingInputThreshold;
    private final double maximumLockingVelocity;
    private final Controller controller;

    /**
     * Keeps track of a target locked position and outputs the power required to hold it.
     * Releases the hold/lock when the input is above lockingInputThreshold updates the lock once maximumLockingVelocity is reached
     */
    public LockController(Controller controller, double lockingInputThreshold, double maximumLockingVelocity) {
        this.lockingInputThreshold = lockingInputThreshold;
        this.maximumLockingVelocity = maximumLockingVelocity;
        this.controller = controller;
    }

    /**
     * @param input    desired motion from joystick
     * @param current  current position
     * @param velocity current velocity
     */
    public double getOutput(double input, double scaledInput, double current, double velocity) {
        error = 0;

        hasInput = Math.abs(input) > lockingInputThreshold;
        if (hasInput) {
            decelerating = true;
            return scaledInput;
        } else if (Math.abs(velocity) < maximumLockingVelocity && decelerating) {
            lockedTarget = current;
            decelerating = false;
            return 0;
        } else if (decelerating) {
            return 0;
        } else {
            error = lockedTarget - current;
            return controller.calculate(lockedTarget, error, velocity);
        }
    }

    public void reset() {
        decelerating = true; // sets new lockedTarget once stopped
        error = 0;
        lockedTarget = 0;
    }

    public double getError() {
        return error;
    }

    public boolean isLocking() {
        return !hasInput && !decelerating;
    }

    public double getLockedTarget() {
        return lockedTarget;
    }

    public static double angleWrap(double angle) {
        angle %= 2 * Math.PI;

        if (angle <= -Math.PI) angle += 2 * Math.PI;
        if (angle > Math.PI) angle -= 2 * Math.PI;

        return angle;
    }
}
