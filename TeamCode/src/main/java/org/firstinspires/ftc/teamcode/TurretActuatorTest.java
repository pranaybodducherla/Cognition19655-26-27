package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PwmControl;

/** Test the linear adjust servo setting for the turret's yellow-ball opening. */
@TeleOp(name = "Turret Opening Adjust Test", group = "Test")
public class TurretActuatorTest extends LinearOpMode {
    private static final double START_POSITION = 0.5;
    private static final double LINEAR_SERVO_STROKE_MM = 30.0;
    private static final double TEST_LOW_POSITION = 0.25;
    private static final double TEST_HIGH_POSITION = 0.75;

    @Override
    public void runOpMode() {
        Servo adjust = hardwareMap.get(Servo.class, "adjust");
        double position = START_POSITION;

        // Make sure the Expansion Hub is actively sending PWM to its servo ports.
        adjust.getController().pwmEnable();
        // Hitec specifies 1050-1950 us for full excursion on the HLS12 linear servo.
        if (adjust instanceof PwmControl) {
            ((PwmControl) adjust).setPwmRange(new PwmControl.PwmRange(1050, 1950));
        }
        adjust.setPosition(position);
        telemetry.addLine("Adjust servo opening test for yellow balls");
        telemetry.addLine("Hold A: move adjust to 0.75 | Hold B: move adjust to 0.25");
        telemetry.addLine("Let go of both: hold the last commanded position.");
        telemetry.addLine("HLS12 PWM range set to 1050-1950 us.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a && !gamepad1.b) position = TEST_HIGH_POSITION;
            else if (gamepad1.b && !gamepad1.a) position = TEST_LOW_POSITION;
            adjust.setPosition(position);

            telemetry.addData("Adjust servo command", "%.4f", position);
            telemetry.addData("Configured servo port", adjust.getPortNumber());
            telemetry.addData("PWM enabled", adjust.getController().getPwmStatus());
            telemetry.addData("Estimated extension", "%.1f / %.1f mm",
                    position * LINEAR_SERVO_STROKE_MM, LINEAR_SERVO_STROKE_MM);
            telemetry.update();
        }
    }
}
