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

/** Combined mecanum drive, turret, intake, transfer, Limelight, and outtake TeleOp. */
@TeleOp(name = "Mecanum + Turret TeleOp", group = "TeleOp")
public class turretTeleop extends LinearOpMode {
    private enum Alliance { RED, BLUE }

    private static final double TURN_DEADBAND = 0.08;
    private static final double SNAP_KP = 1.8;
    private static final double SNAP_MAX_TURN = 0.45;
    private static final double SNAP_TOLERANCE = Math.toRadians(2.0);
    private static final double ADJUST_SERVO_POSITION = 0.30;
    private static final double OUTTAKE_POWER_STEP_PER_SECOND = 0.5;
    private static final double OUTTAKE_POWER_DEFAULT = 0.5;
    // The Axon servo is commanded to this starting position when TeleOp begins.
    // Axon programmer screenshot shows 90 degrees left + 90 degrees right,
    // with a 500-2500 us signal range: 180 degrees total servo travel.
    private static final double TURRET_START_POSITION = 0.5;
    private static final double TURRET_SERVO_RANGE_DEGREES = 180.0;
    // The turret turns farther than the old 1:1 assumption for each servo
    // command. Start with half the command angle; tune from measured motion.
    private static final double TURRET_COMMAND_SCALE = 0.5;
    private static final double TURRET_LIMIT_DEGREES = 60.0;
    private static final double TURRET_MANUAL_RATE_PER_SECOND = 0.12;
    private static final double TURRET_MANUAL_DEADBAND = 0.08;
    private static final double AIM_DEADBAND_DEGREES = 1.0;
    // Positive tx means the target is right of camera center; positive servo
    // command moves the turret toward the right on this robot.
    private static final double AIM_CORRECTION_DIRECTION = 1.0;
    private static final int LIMELIGHT_APRILTAG_PIPELINE = 0;

    // Tune with measured shots. Distance is camera-space forward distance in meters.
    private static final double NEAR_DISTANCE_M = 1.0;
    private static final double NEAR_SHOOTER_POWER = 0.5;
    private static final double FAR_DISTANCE_M = 3.0;
    private static final double FAR_SHOOTER_POWER = 0.8;

    @Override
    public void runOpMode() {
        HardwarePushbot robot = new HardwarePushbot(hardwareMap);
        Servo turretServo = hardwareMap.get(Servo.class, "turret");
        Servo adjustServo = hardwareMap.get(Servo.class, "adjust");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotor transfer = hardwareMap.get(DcMotor.class, "transfer");
        Limelight3A limelight = optionalLimelight();
        Alliance selectedAlliance = selectAllianceBeforeStart();

        double turretPosition = TURRET_START_POSITION;
        double turretTargetPosition = TURRET_START_POSITION;
        // Capture the commanded startup point as this run's center reference.
        final double turretCenterAtStart = turretPosition;
        final double turretMinPosition = Range.clip(turretCenterAtStart
                - TURRET_LIMIT_DEGREES / TURRET_SERVO_RANGE_DEGREES * TURRET_COMMAND_SCALE,
                0.0, 1.0);
        final double turretMaxPosition = Range.clip(turretCenterAtStart
                + TURRET_LIMIT_DEGREES / TURRET_SERVO_RANGE_DEGREES * TURRET_COMMAND_SCALE,
                0.0, 1.0);
        double outtakePower = OUTTAKE_POWER_DEFAULT;
        int outtakeMode = 0;
        int transferMode = 0;
        int intakeMode = 0;
        boolean slowMode = false;
        boolean snapMode = false;
        boolean brakeEnabled = true;
        boolean wasManuallyTurning = false;
        boolean previousLeftBumper = false;
        boolean previousRightBumper = false;
        boolean previousBack = false;
        boolean previousA = false;
        boolean previousB = false;
        boolean previousX = false;
        boolean previousY = false;
        boolean previousLeftBumper2 = false;
        boolean previousRightBumper2 = false;
        double snapHeading = 0;
        long previousTime = System.nanoTime();

        turretServo.setPosition(turretPosition);
        turretServo.getController().pwmEnable();
        if (turretServo instanceof PwmControl) {
            ((PwmControl) turretServo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        turretServo.setPosition(turretPosition);
        adjustServo.getController().pwmEnable();
        if (adjustServo instanceof PwmControl) {
            ((PwmControl) adjustServo).setPwmRange(new PwmControl.PwmRange(1050, 1950));
        }
        adjustServo.setPosition(ADJUST_SERVO_POSITION);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setPower(0);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setPower(0);
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(LIMELIGHT_APRILTAG_PIPELINE);
            limelight.start();
        }

        telemetry.addLine("Drive: left stick move, right stick X turn");
        telemetry.addLine("GAMEPAD 1 drive: left stick move, right stick X turn");
        telemetry.addLine("G1 LB: slow toggle | G1 RB: 90° snap toggle | G1 Back: brake/coast");
        telemetry.addLine("GAMEPAD 1 A/B: intake OUT/IN toggles");
        telemetry.addData("Alliance locked", selectedAlliance);
        telemetry.addLine("Turret: G2 left stick X or G1/G2 D-pad left/right");
        telemetry.addLine("Adjust servo fixed at 0.30 for yellow-ball size.");
        telemetry.addLine("G2 X/Y outtake forward/reverse toggles | RT/LT shooter power");
        telemetry.addLine("G2: hold right stick button for Limelight auto aim + distance power");
        telemetry.addLine("G2 LB/RB: transfer motor forward/reverse toggle | both: stop");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = Math.min((now - previousTime) / 1_000_000_000.0, 0.1);
            previousTime = now;

            if (gamepad1.left_bumper && !previousLeftBumper) slowMode = !slowMode;
            if (gamepad1.right_bumper && !previousRightBumper) {
                snapMode = !snapMode;
                wasManuallyTurning = false;
                if (snapMode) snapHeading = nearestRightAngle(robot.headingRadians());
            }
            if (gamepad1.back && !previousBack) {
                brakeEnabled = !brakeEnabled;
                robot.setBrakeEnabled(brakeEnabled);
            }
            previousLeftBumper = gamepad1.left_bumper;
            previousRightBumper = gamepad1.right_bumper;
            previousBack = gamepad1.back;

            boolean aPressed = gamepad1.a && !previousA;
            boolean bPressed = gamepad1.b && !previousB;
            if (aPressed && bPressed) intakeMode = 0;
            else if (aPressed) intakeMode = intakeMode == 1 ? 0 : 1;
            else if (bPressed) intakeMode = intakeMode == -1 ? 0 : -1;
            previousA = gamepad1.a;
            previousB = gamepad1.b;

            double scale = slowMode ? 0.35 : 1.0;
            double forward = -gamepad1.left_stick_y * scale;
            double strafe = gamepad1.left_stick_x * scale;
            double turn = gamepad1.right_stick_x * scale;
            if (Math.abs(turn) < TURN_DEADBAND) {
                if (snapMode) {
                    if (wasManuallyTurning) snapHeading = nearestRightAngle(robot.headingRadians());
                    double error = wrapRadians(snapHeading - robot.headingRadians());
                    turn = Math.abs(error) < SNAP_TOLERANCE ? 0
                            : Range.clip(-SNAP_KP * error, -SNAP_MAX_TURN, SNAP_MAX_TURN);
                } else turn = 0;
                wasManuallyTurning = false;
            } else wasManuallyTurning = true;
            robot.drive(forward, strafe, turn);
            robot.runIntake(intakeMode);
            adjustServo.setPosition(ADJUST_SERVO_POSITION);

            // Hold R3 to enable Limelight auto-aim. Manual rotation takes priority.
            boolean autoEnabled = gamepad2.right_stick_button && limelight != null;
            double manualTurret = Math.abs(gamepad2.left_stick_x) > TURRET_MANUAL_DEADBAND
                    ? gamepad2.left_stick_x
                    : gamepad2.dpad_right || gamepad1.dpad_right ? 1.0
                    : gamepad2.dpad_left || gamepad1.dpad_left ? -1.0 : 0.0;
            boolean turretManualOverride = manualTurret != 0.0;
            if (turretManualOverride) {
                turretTargetPosition += manualTurret * TURRET_MANUAL_RATE_PER_SECOND * dt;
            }

            boolean transferForwardPressed = gamepad2.left_bumper && !previousLeftBumper2;
            boolean transferReversePressed = gamepad2.right_bumper && !previousRightBumper2;
            if (transferForwardPressed && transferReversePressed) transferMode = 0;
            else if (transferForwardPressed) transferMode = transferMode == 1 ? 0 : 1;
            else if (transferReversePressed) transferMode = transferMode == -1 ? 0 : -1;
            previousLeftBumper2 = gamepad2.left_bumper;
            previousRightBumper2 = gamepad2.right_bumper;
            transfer.setPower(transferMode);

            LLResult vision = limelight == null ? null : limelight.getLatestResult();
            LLResultTypes.FiducialResult selectedTag = null;
            double targetDistanceM = Double.NaN;
            double targetTx = Double.NaN;
            if (vision != null && vision.isValid()) {
                for (LLResultTypes.FiducialResult tag : vision.getFiducialResults()) {
                    if (!isAllianceTag(tag.getFiducialId(), selectedAlliance)) continue;
                    Pose3D pose = tag.getTargetPoseCameraSpace();
                    if (pose == null) continue;
                    double distance = pose.getPosition().toUnit(DistanceUnit.METER).z;
                    if (!Double.isFinite(distance) || distance <= 0) continue;
                    if (selectedTag == null || distance < targetDistanceM) {
                        selectedTag = tag;
                        targetDistanceM = distance;
                    }
                }
                if (selectedTag != null) targetTx = selectedTag.getTargetXDegrees();
            }

            boolean targetUsable = selectedTag != null;
            if (autoEnabled && !turretManualOverride && targetUsable) {
                // Limelight tx is an absolute camera-relative angle. Convert it
                // to a bounded servo target instead of integrating tx each loop.
                double offset = Math.abs(targetTx) <= AIM_DEADBAND_DEGREES ? 0.0 : targetTx;
                turretTargetPosition = turretCenterAtStart
                        + AIM_CORRECTION_DIRECTION * offset / TURRET_SERVO_RANGE_DEGREES
                        * TURRET_COMMAND_SCALE;
            }
            turretTargetPosition = Range.clip(turretTargetPosition,
                    turretMinPosition, turretMaxPosition);
            // The servo moves toward this bounded target itself.
            turretPosition = turretTargetPosition;
            turretServo.setPosition(turretPosition);

            outtakePower = Range.clip(outtakePower
                    + (gamepad2.right_trigger - gamepad2.left_trigger)
                    * OUTTAKE_POWER_STEP_PER_SECOND * dt, 0.0, 1.0);
            boolean automaticPower = autoEnabled && targetUsable;
            if (automaticPower) {
                double fraction = Range.clip((targetDistanceM - NEAR_DISTANCE_M)
                        / (FAR_DISTANCE_M - NEAR_DISTANCE_M), 0.0, 1.0);
                outtakePower = Range.clip(NEAR_SHOOTER_POWER
                        + fraction * (FAR_SHOOTER_POWER - NEAR_SHOOTER_POWER), 0.0, 1.0);
            }

            boolean xPressed = gamepad2.x && !previousX;
            boolean yPressed = gamepad2.y && !previousY;
            if (xPressed && yPressed) outtakeMode = 0;
            else if (xPressed) outtakeMode = outtakeMode == 1 ? 0 : 1;
            else if (yPressed) outtakeMode = outtakeMode == -1 ? 0 : -1;
            previousX = gamepad2.x;
            previousY = gamepad2.y;
            outtake.setPower(outtakeMode * outtakePower);

            telemetry.addData("Slow mode", slowMode ? "ON" : "OFF");
            telemetry.addData("90-degree snap", snapMode ? "ON" : "OFF");
            telemetry.addData("Drive brake", brakeEnabled ? "BRAKE" : "FLOAT");
            telemetry.addData("Heading", "%.1f°", Math.toDegrees(robot.headingRadians()));
            telemetry.addData("Intake", intakeMode > 0 ? "OUT" : intakeMode < 0 ? "IN" : "OFF");
            telemetry.addData("Alliance", selectedAlliance);
            telemetry.addData("Auto aim + power", autoEnabled ? "HELD / ON" : limelight == null ? "NO LIMELIGHT" : "OFF");
            telemetry.addData("Aim status", !autoEnabled ? "OFF"
                    : turretManualOverride ? "MANUAL OVERRIDE"
                    : !targetUsable ? "NO MATCHING ALLIANCE TAG"
                    : Math.abs(targetTx) <= AIM_DEADBAND_DEGREES ? "CENTERED" : "CORRECTING");
            telemetry.addData("Turret control", turretManualOverride ? "MANUAL"
                    : autoEnabled ? "AUTO AIM" : "HOLD POSITION");
            telemetry.addData("Turret manual input", "%.2f", manualTurret);
            telemetry.addData("Turret command", "%.3f", turretPosition);
            telemetry.addData("Turret target", "%.3f", turretTargetPosition);
            telemetry.addData("Turret command limits", "%.4f to %.4f",
                    turretMinPosition, turretMaxPosition);
            telemetry.addData("Tags detected", vision == null ? 0 : vision.getFiducialResults().size());
            telemetry.addData("Selected tag", selectedTag == null ? "none" : selectedTag.getFiducialId());
            telemetry.addData("Tag offset", Double.isFinite(targetTx) ? String.format("%.1f°", targetTx) : "n/a");
            telemetry.addData("Tag distance", Double.isFinite(targetDistanceM)
                    ? String.format("%.2f m", targetDistanceM) : "n/a");
            telemetry.addData("Outtake", outtakeMode > 0 ? "FORWARD" : outtakeMode < 0 ? "REVERSE" : "OFF");
            telemetry.addData("Outtake power", "%.2f (%s)", outtakePower, automaticPower ? "auto" : "manual");
            telemetry.addData("Transfer", transferMode > 0 ? "FORWARD" : transferMode < 0 ? "REVERSE" : "OFF");
            telemetry.addData("Transfer power", transferMode);
            telemetry.update();
        }

        robot.stop();
        robot.runIntake(0);
        outtake.setPower(0);
        transfer.setPower(0);
        if (limelight != null) limelight.stop();
    }

    private Limelight3A optionalLimelight() {
        try {
            return hardwareMap.get(Limelight3A.class, "limelight");
        } catch (IllegalArgumentException e) {
            return null;
        }
    }

    /** Select alliance during INIT with gamepad 1 D-pad left/right; Play locks it in. */
    private Alliance selectAllianceBeforeStart() {
        Alliance selection = Alliance.RED;
        boolean previousLeft = false;
        boolean previousRight = false;
        while (!isStarted() && !isStopRequested()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            if (left && !previousLeft) selection = Alliance.RED;
            if (right && !previousRight) selection = Alliance.BLUE;
            previousLeft = left;
            previousRight = right;

            telemetry.addLine("INIT alliance select: G1 D-pad LEFT = RED | RIGHT = BLUE");
            telemetry.addLine("Press PLAY to lock selection");
            telemetry.addData("Selected alliance", selection);
            telemetry.addData("Limelight pipeline", LIMELIGHT_APRILTAG_PIPELINE);
            telemetry.update();
            sleep(20);
        }
        return selection;
    }

    private static boolean isAllianceTag(int tagId, Alliance alliance) {
        return alliance == Alliance.RED
                ? tagId >= 30 && tagId <= 37
                : tagId >= 38 && tagId <= 45;
    }

    private static double nearestRightAngle(double heading) {
        return Math.rint(heading / (Math.PI / 2.0)) * (Math.PI / 2.0);
    }

    private static double wrapRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
