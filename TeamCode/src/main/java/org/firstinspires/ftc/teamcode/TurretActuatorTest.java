package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/** Test the linear adjust servo setting for the turret's yellow-ball opening. */
@TeleOp(name = "Turret Opening Adjust Test", group = "Test")
public class TurretActuatorTest extends LinearOpMode {
    private static final double START_POSITION = 0.5;
    private static final double LINEAR_SERVO_STROKE_MM = 30.0;
    // 0.05 of a 30 mm stroke is about 1.5 mm per button press.
    private static final double ADJUST_STEP = 0.05;

    @Override
    public void runOpMode() {
        Servo adjust = hardwareMap.get(Servo.class, "adjust");
        double position = START_POSITION;
        boolean previousUp = false;
        boolean previousDown = false;

        adjust.setPosition(position);
        telemetry.addLine("Adjust servo opening test for yellow balls");
        telemetry.addLine("Press D-pad up/down to adjust; each press changes 0.05 (~1.5 mm).");
        telemetry.addLine("Check the opening with a yellow ball; record the useful setting.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean upPressed = gamepad1.dpad_up && !previousUp;
            boolean downPressed = gamepad1.dpad_down && !previousDown;
            if (upPressed && !downPressed) position += ADJUST_STEP;
            if (downPressed && !upPressed) position -= ADJUST_STEP;
            position = Range.clip(position, 0.0, 1.0);
            previousUp = gamepad1.dpad_up;
            previousDown = gamepad1.dpad_down;
            adjust.setPosition(position);

            telemetry.addData("Adjust servo command", "%.4f", position);
            telemetry.addData("Estimated extension", "%.1f / %.1f mm",
                    position * LINEAR_SERVO_STROKE_MM, LINEAR_SERVO_STROKE_MM);
            telemetry.update();
        }
    }
}
