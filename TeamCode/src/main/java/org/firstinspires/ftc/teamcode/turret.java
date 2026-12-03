package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/** Standalone turret, linear-adjuster, and outtake test OpMode. */
@TeleOp(name = "Turret Set up", group = "Test")
public class turret extends LinearOpMode {
    private static final double SERVO_STEP_PER_SECOND = 0.35;
    private static final double LINEAR_SERVO_STROKE_MM = 30.0;
    private static final double OUTTAKE_POWER = 1.0;

    @Override
    public void runOpMode() {
        Servo turretServo = hardwareMap.get(Servo.class, "turret");
        Servo adjustServo = hardwareMap.get(Servo.class, "adjust");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");


        double turretPosition = 0.5;
        double adjustPosition = 0.5;
        int outtakeMode = 0; // 0=off, 1=forward, -1=reverse
        boolean previousX = false;
        boolean previousY = false;
        long previousTime = System.nanoTime();

        turretServo.setPosition(turretPosition);
        adjustServo.setPosition(adjustPosition);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setPower(0);

        telemetry.addLine("D-pad left/right: turn turret | D-pad up/down: adjust opening");
        telemetry.addLine("X: toggle outtake forward | Y: toggle outtake reverse");
        telemetry.addLine("Servo commands are limited to 0.0-1.0; test carefully near endpoints.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = Math.min((now - previousTime) / 1_000_000_000.0, 0.1);
            previousTime = now;
            double step = SERVO_STEP_PER_SECOND * dt;

            if (gamepad1.dpad_right) turretPosition += step;
            if (gamepad1.dpad_left) turretPosition -= step;
            if (gamepad1.dpad_up) adjustPosition += step;
            if (gamepad1.dpad_down) adjustPosition -= step;
            turretPosition = Range.clip(turretPosition, 0.0, 1.0);
            adjustPosition = Range.clip(adjustPosition, 0.0, 1.0);
            turretServo.setPosition(turretPosition);
            adjustServo.setPosition(adjustPosition);

            boolean xPressed = gamepad1.x && !previousX;
            boolean yPressed = gamepad1.y && !previousY;
            if (xPressed && yPressed) {
                outtakeMode = 0;
            } else if (xPressed) {
                outtakeMode = outtakeMode == 1 ? 0 : 1;
            } else if (yPressed) {
                outtakeMode = outtakeMode == -1 ? 0 : -1;
            }
            previousX = gamepad1.x;
            previousY = gamepad1.y;
            outtake.setPower(outtakeMode * OUTTAKE_POWER);

            double estimatedExtensionMm = adjustPosition * LINEAR_SERVO_STROKE_MM;
            telemetry.addData("Turret command", "%.3f", turretPosition);
            telemetry.addData("Adjust command", "%.3f", adjustPosition);
            telemetry.addData("Adjust estimated extension", "%.1f / %.1f mm",
                    estimatedExtensionMm, LINEAR_SERVO_STROKE_MM);
            telemetry.addData("Outtake", outtakeMode > 0 ? "FORWARD" : outtakeMode < 0 ? "REVERSE" : "OFF");
            telemetry.addData("Outtake velocity", "%.0f ticks/sec", outtake.getVelocity());
            telemetry.update();
        }

        outtake.setPower(0);
    }
}
