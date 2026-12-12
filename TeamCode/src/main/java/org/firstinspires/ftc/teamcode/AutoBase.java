package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Shared setup and movement helpers for the autonomous routines. */
public abstract class AutoBase extends LinearOpMode {
    private static final double TURN_KP = 1.8;
    private static final double TURN_MAX_POWER = 0.35;
    private static final double TURN_MIN_POWER = 0.10;
    private static final double TURN_TOLERANCE_RADIANS = Math.toRadians(2.0);
    protected HardwarePushbot robot;

    protected void initializeRobot() {
        robot = new HardwarePushbot(hardwareMap);
    }

    /** Drive with drive.java axis signs: forward, strafe right, and turn right are positive. */
    protected void driveFor(double forward, double strafe, double turn, long milliseconds) {
        if (!opModeIsActive()) return;
        robot.drive(forward, strafe, turn);
        sleep(milliseconds);
        robot.stop();
    }

    /** Turn to a heading in degrees from the IMU reset heading (positive is left/CCW). */
    protected void turnToHeading(double targetDegrees, long timeoutMs) {
        if (!opModeIsActive()) return;
        double target = Math.toRadians(targetDegrees);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < timeoutMs) {
            double error = wrapRadians(target - robot.headingRadians());
            if (Math.abs(error) <= TURN_TOLERANCE_RADIANS) break;

            double turn = Range.clip(-TURN_KP * error, -TURN_MAX_POWER, TURN_MAX_POWER);
            if (Math.abs(turn) < TURN_MIN_POWER) turn = Math.copySign(TURN_MIN_POWER, turn);
            robot.drive(0, 0, turn);
            idle();
        }
        robot.stop();
    }

    private static double wrapRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
