package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** BIOBUZZ concept: clear red top start, shoot preload, then park in red loading zone. */
@Autonomous(name = "RedAutoTop", group = "Autonomous")
public class RedAutoTop extends AutoBase {
    private static final double SHOOTER_POWER = 0.85;
    private static final double INTAKE_FEED_POWER = -0.8; // TeleOp convention: reverse pulls IN
    private static final double TURN_KP = 1.8;
    private static final double MAX_TURN = 0.35;
    private static final double TURN_TOLERANCE = Math.toRadians(2.0);

    @Override
    public void runOpMode() {
        initializeRobot();
        Servo turret = hardwareMap.get(Servo.class, "turret");
        Servo adjust = hardwareMap.get(Servo.class, "adjust");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");

        // Initial shooting setup; tune these positions on the real robot.
        turret.setPosition(0.5);
        adjust.setPosition(0.5);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setPower(0);

        telemetry.addLine("BIOBUZZ Red Top: clear start -> shoot preload -> park");
        telemetry.addLine("Shooting positions and timed drive distances need field tuning.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        robot.imu.resetYaw(); // Red top starts aimed toward the center of the field.
        try {
            telemetry.addLine("1/4  Clearing the wall");
            telemetry.update();
            driveFor(0.35, 0, 0, 900);

            telemetry.addLine("2/4  Aiming at the red Hive");
            telemetry.update();
            turnToHeading(-20, 1200);

            telemetry.addLine("3/4  Launching preload pollen");
            telemetry.update();
            outtake.setPower(SHOOTER_POWER);
            sleep(700); // let the flywheel spin up
            robot.runIntake(INTAKE_FEED_POWER);
            sleep(1900); // feed the preload into the shooter
            robot.runIntake(0);
            sleep(250);
            outtake.setPower(0);

            telemetry.addLine("4/4  Driving to the red loading-zone park");
            telemetry.update();
            turnToHeading(118, 1600);
            driveFor(0.35, 0, 0, 1500);
        } finally {
            robot.stop();
            robot.runIntake(0);
            outtake.setPower(0);
        }
    }

    /** Turn to an IMU heading. Positive drive yaw turns right; positive IMU yaw is CCW. */
    private void turnToHeading(double targetDegrees, long timeoutMs) {
        ElapsedTime timer = new ElapsedTime();
        double target = Math.toRadians(targetDegrees);
        while (opModeIsActive() && timer.milliseconds() < timeoutMs) {
            double error = wrapRadians(target - robot.headingRadians());
            if (Math.abs(error) <= TURN_TOLERANCE) break;
            double turn = Range.clip(-TURN_KP * error, -MAX_TURN, MAX_TURN);
            robot.drive(0, 0, turn);
            idle();
        }
        robot.stop();
    }

    private static double wrapRadians(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
