package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

/** Standalone turret, linear-adjuster, and outtake test OpMode. */
@TeleOp(name = "Turret Set up", group = "Test")
public class turret extends LinearOpMode {
    private static final double TURRET_MANUAL_RATE_PER_SECOND = 0.06;
    private static final double LINEAR_SERVO_STROKE_MM = 30.0;
    private static final double OUTTAKE_POWER_STEP_PER_SECOND = 0.5;
    private static final double OUTTAKE_POWER_DEFAULT = 0.5;
    private static final double AIM_RATE_PER_DEGREE = 0.004;
    private static final double AIM_MAX_RATE = 0.03;
    private static final double AIM_DEADBAND_DEGREES = 1.5;
    private static final int LIMELIGHT_APRILTAG_PIPELINE = 0;
    // Match the Axon programmer settings shown: 500-2500 us and 180 degrees total.
    // These bounds are +/-30 degrees from the commanded startup center, assuming
    // a direct 1:1 linkage between servo rotation and turret rotation.
    private static final double TURRET_START_POSITION = 0.5;
    private static final double TURRET_SERVO_RANGE_DEGREES = 180.0;
    private static final double TURRET_LIMIT_DEGREES = 30.0;
    private static final double TURRET_MIN_POSITION = TURRET_START_POSITION
            - TURRET_LIMIT_DEGREES / TURRET_SERVO_RANGE_DEGREES;
    private static final double TURRET_MAX_POSITION = TURRET_START_POSITION
            + TURRET_LIMIT_DEGREES / TURRET_SERVO_RANGE_DEGREES;
    // BIOBUZZ HIVE target. Leave disabled until the actual shot target/IDs are confirmed.
    // The 2026-27 field uses AprilTag clusters; IDs can be read in telemetry while testing.
    private static final boolean FILTER_TAG_IDS = false;
    private static final int[] ALLOWED_TAG_IDS = {};

    // Replace these four values with measured shooter calibration points.
    // Distance is the AprilTag's camera-space Z distance, in meters.
    private static final double NEAR_DISTANCE_M = 1.0;
    private static final double NEAR_SHOOTER_POWER = 0.5;
    private static final double FAR_DISTANCE_M = 3.0;
    private static final double FAR_SHOOTER_POWER = 0.8;

    @Override
    public void runOpMode() {
        Servo turretServo = hardwareMap.get(Servo.class, "turret");
        Servo adjustServo = hardwareMap.get(Servo.class, "adjust");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        Limelight3A limelight = optionalLimelight();


        double turretPosition = TURRET_START_POSITION;
        double adjustPosition = 0.5;
        double outtakePower = OUTTAKE_POWER_DEFAULT;
        int outtakeMode = 0; // 0=off, 1=forward, -1=reverse
        boolean previousX = false;
        boolean previousY = false;
        boolean previousRightBumper = false;
        boolean autoEnabled = false;
        long previousTime = System.nanoTime();

        turretServo.setPosition(turretPosition);
        turretServo.getController().pwmEnable();
        if (turretServo instanceof PwmControl) {
            ((PwmControl) turretServo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        turretServo.setPosition(turretPosition);
        adjustServo.setPosition(adjustPosition);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setPower(0);
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(LIMELIGHT_APRILTAG_PIPELINE);
            limelight.start(); // starts polling the configured AprilTag pipeline 0
        }

        telemetry.addLine("D-pad L/R: manual turret | RB: toggle auto aim + distance power");
        telemetry.addLine("D-pad U/D: adjust opening | X: toggle shooter forward | Y: reverse");
        telemetry.addLine("RT/LT: increase/decrease shooter power");
        telemetry.addData("Limelight", limelight == null ? "not configured; manual control available" : "ready");
        telemetry.addLine("Servo commands are limited to 0.0-1.0; test carefully near endpoints.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = Math.min((now - previousTime) / 1_000_000_000.0, 0.1);
            previousTime = now;
            double adjustStep = 0.35 * dt;
            double manualTurret = (gamepad1.dpad_right ? 1.0 : 0.0)
                    - (gamepad1.dpad_left ? 1.0 : 0.0);
            turretPosition += manualTurret * TURRET_MANUAL_RATE_PER_SECOND * dt;
            if (gamepad1.dpad_up) adjustPosition += adjustStep;
            if (gamepad1.dpad_down) adjustPosition -= adjustStep;

            boolean rightBumperPressed = gamepad1.right_bumper && !previousRightBumper;
            if (rightBumperPressed && limelight != null) autoEnabled = !autoEnabled;
            previousRightBumper = gamepad1.right_bumper;

            LLResult vision = limelight == null ? null : limelight.getLatestResult();
            boolean targetVisible = vision != null && vision.isValid()
                    && !vision.getFiducialResults().isEmpty();
            double targetDistanceM = Double.NaN;
            LLResultTypes.FiducialResult selectedTag = null;
            double selectedTagTx = Double.NaN;
            if (targetVisible) {
                for (LLResultTypes.FiducialResult tag : vision.getFiducialResults()) {
                    if (FILTER_TAG_IDS && !isAllowedTag(tag.getFiducialId())) continue;
                    Pose3D pose = tag.getTargetPoseCameraSpace();
                    if (pose == null) continue;
                    double distance = pose.getPosition().toUnit(DistanceUnit.METER).z;
                    if (!Double.isFinite(distance) || distance <= 0) continue;
                    // Aim and range from the same valid tag, preferring the closest
                    // eligible target if more than one field tag is visible.
                    if (selectedTag == null || distance < targetDistanceM) {
                        selectedTag = tag;
                        selectedTagTx = tag.getTargetXDegrees();
                        targetDistanceM = distance;
                    }
                }
            }

            boolean targetUsable = selectedTag != null;
            if (autoEnabled && manualTurret == 0 && targetUsable
                    && Math.abs(selectedTagTx) > AIM_DEADBAND_DEGREES) {
                double aimRate = Range.clip(selectedTagTx * AIM_RATE_PER_DEGREE,
                        -AIM_MAX_RATE, AIM_MAX_RATE);
                turretPosition -= aimRate * dt;
            }
            turretPosition = Range.clip(turretPosition,
                    TURRET_MIN_POSITION, TURRET_MAX_POSITION);
            adjustPosition = Range.clip(adjustPosition, 0.0, 1.0);
            turretServo.setPosition(turretPosition);
            adjustServo.setPosition(adjustPosition);

            outtakePower = Range.clip(outtakePower
                    + (gamepad1.right_trigger - gamepad1.left_trigger)
                    * OUTTAKE_POWER_STEP_PER_SECOND * dt, 0.0, 1.0);

            boolean automaticPowerAvailable = autoEnabled && targetUsable;
            if (automaticPowerAvailable) {
                double fraction = (targetDistanceM - NEAR_DISTANCE_M)
                        / (FAR_DISTANCE_M - NEAR_DISTANCE_M);
                fraction = Range.clip(fraction, 0.0, 1.0);
                outtakePower = Range.clip(NEAR_SHOOTER_POWER
                        + fraction * (FAR_SHOOTER_POWER - NEAR_SHOOTER_POWER), 0.0, 1.0);
            }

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
            outtake.setPower(outtakeMode * outtakePower);

            double estimatedExtensionMm = adjustPosition * LINEAR_SERVO_STROKE_MM;
            telemetry.addData("Turret command", "%.3f", turretPosition);
            telemetry.addData("Turret command limits", "%.4f to %.4f",
                    TURRET_MIN_POSITION, TURRET_MAX_POSITION);
            telemetry.addData("Adjust command", "%.3f", adjustPosition);
            telemetry.addData("Adjust estimated extension", "%.1f / %.1f mm",
                    estimatedExtensionMm, LINEAR_SERVO_STROKE_MM);
            telemetry.addData("Auto aim + power", limelight == null ? "unavailable" : autoEnabled ? "ON" : "OFF");
            telemetry.addData("AprilTags detected", vision == null ? 0 : vision.getFiducialResults().size());
            telemetry.addData("Selected tag", selectedTag == null ? "none" : selectedTag.getFiducialId());
            if (selectedTag != null) {
                telemetry.addData("Selected tag tx", "%.1f°", selectedTagTx);
            }
            telemetry.addData("Tag distance", Double.isNaN(targetDistanceM) ? "unavailable"
                    : String.format("%.2f m", targetDistanceM));
            telemetry.addData("Power mode", automaticPowerAvailable ? "distance-calibrated" : "manual");
            telemetry.addData("Outtake", outtakeMode > 0 ? "FORWARD" : outtakeMode < 0 ? "REVERSE" : "OFF");
            telemetry.addData("Outtake power", "%.2f", outtakePower);
            telemetry.addData("Outtake velocity", "%.0f ticks/sec", outtake.getVelocity());
            telemetry.update();
        }

        outtake.setPower(0);
        if (limelight != null) limelight.stop();
    }

    private Limelight3A optionalLimelight() {
        try {
            return hardwareMap.get(Limelight3A.class, "limelight");
        } catch (IllegalArgumentException e) {
            return null;
        }
    }

    private boolean isAllowedTag(int tagId) {
        for (int allowedId : ALLOWED_TAG_IDS) {
            if (tagId == allowedId) return true;
        }
        return false;
    }
}
